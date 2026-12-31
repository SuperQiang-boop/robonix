"""Single-session SSH transport for the existing G1 SDK IPC. No TCP listener."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import secrets
import select
import socket
import struct
import subprocess
import sys
import tempfile
import time

COMMAND = struct.Struct('<BBiii10s')
TIMEOUT = .25
BASE = Path(__file__).resolve().parent


def write(fd, obj):
    data = json.dumps(obj).encode()+b'\n'
    if len(data) > 4096 or os.write(fd, data) != len(data):
        raise IOError('incomplete frame')


def read(fd, deadline):
    data = bytearray()
    while len(data) < 4096:
        wait = deadline-time.monotonic()
        if wait <= 0 or not select.select([fd], [], [], wait)[0]:
            raise TimeoutError('heartbeat expired')
        chunk = os.read(fd, 4096)
        if not chunk:
            raise EOFError('link closed')
        data.extend(chunk)
        if data.endswith(b'\n'):
            return json.loads(data)
    raise ValueError('oversize frame')


def validate(command):
    kind, _, x, y, yaw, reserved = COMMAND.unpack(command)
    if kind != 1 or any(reserved) or abs(x)>2500 or abs(y)>1500 or abs(yaw)>3000:
        raise ValueError('invalid command or manual limits exceeded')
    return bool(x or y or yaw)


def serve(peer, incoming, outgoing, live):
    arm = None
    result = None
    last_feedback = 0
    last_motion = -1
    moving = False
    deadline = time.monotonic()+5
    try:
        while True:
            packets = []
            state = None
            for _ in range(64):
                try:
                    msg = peer.recv(128, socket.MSG_DONTWAIT)
                except BlockingIOError:
                    break
                if len(msg)==76 and msg[:2]==b'\x03\x01':
                    state = msg
                    last_feedback = (0 if any(msg[4:8]) else struct.unpack_from('<Q', msg, 24)[0])
                elif len(msg)==16 and msg[0]==2:
                    packets.append(msg.hex())
                    if msg[13] or msg[2] not in (0, 1):
                        raise RuntimeError('daemon rejected command')
                else:
                    raise IOError('bad SDK packet or disconnected')
            if state:
                packets.append(state.hex())
            if arm and arm.poll() is not None:
                result = arm.returncode
                arm = None
            nonce = secrets.token_hex(8)
            start = time.monotonic()
            write(outgoing, [nonce, packets, result])
            result = None
            echo, raw, action = read(incoming, deadline)
            if echo == nonce and raw is None and not live and not action:
                return
            now = time.monotonic()
            if echo != nonce or now >= deadline or now-start >= TIMEOUT:
                raise TimeoutError('stale response')
            deadline = now+TIMEOUT
            if raw or action:
                if not live or not 0 <= time.monotonic_ns()-last_feedback <= 150_000_000:
                    raise RuntimeError('outputs disabled or stale feedback')
            if raw:
                cmd = bytes.fromhex(raw)
                moving = validate(cmd)
                if moving and (arm or action):
                    raise RuntimeError('simultaneous arm and chassis command')
                if moving:
                    last_motion = now
                peer.sendall(cmd)
            if action:
                if moving or now - last_motion < 1:
                    raise RuntimeError('chassis not idle')
                if arm or not isinstance(action,str) or len(action)>64:
                    raise ValueError('invalid arm request')
                arm = subprocess.Popen([str(BASE/'g1_arm/g1_arm_action_cli'),
                    '--interface','eth0','--action',action,'--motion-ack','G1_ARM_ACTIONS_APPROVED'],
                    stdin=subprocess.DEVNULL, stdout=sys.stderr)
            time.sleep(max(0, .02-(time.monotonic()-start)))
    finally:
        # EOF triggers DaemonCore::OnDisconnect even if the laptop is unreachable.
        peer.close()
        if arm and arm.poll() is None:
            arm.terminate()
            arm.wait(timeout=2)


def onboard(live):
    with (BASE.parent/'control.lock').open('a') as lock, tempfile.TemporaryDirectory() as tmp:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        path = tmp+'/sdk.sock'
        args = [str(BASE/'g1_chassis/g1_loco_daemon'), '--socket',path,
                '--interface','eth0','--state-topic','rt/odommodestate',
                '--watchdog-ms','300','--max-vx','.25','--max-vy','.15','--max-wz','.30']
        if live:
            args += ['--allow-motion','--motion-ack','G1_PHYSICAL_MOTION_APPROVED']
        daemon = subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=sys.stderr)
        try:
            for _ in range(100):
                if Path(path).exists() or daemon.poll() is not None:
                    break
                time.sleep(.05)
            with socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET) as peer:
                peer.connect(path)
                serve(peer,0,1,live)
        finally:
            daemon.terminate()
            daemon.wait(timeout=5)


def listener(path):
    sock = socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET)
    sock.bind(path)
    sock.listen(1)
    sock.settimeout(10)
    return sock


def laptop(path,live):
    os.umask(0o077)
    with listener(path) as server, listener(path+'.arm') as arms:
        adapter,_ = server.accept()
        adapter.setblocking(False)
        with adapter:
            if os.getenv('G1_NX_MODE'):
                exchange(adapter, arms, False, probe=True)
                ready = Path(path + '.ready')
                deadline = time.monotonic() + 300
                while not ready.exists():
                    if time.monotonic() > deadline or select.select([adapter, arms], [], [], .1)[0]:
                        raise RuntimeError('unexpected request or timeout during Scene startup')
                ready.unlink()
                if select.select([adapter, arms], [], [], 0)[0]:
                    raise RuntimeError('pending command before startup')
            exchange(adapter, arms, live)


def exchange(adapter, arms, live, probe=False):
    cmd = ['ssh','-T','-F',os.environ['G1_WIFI_SSH'],os.environ['NX_HOST'],
           'exec python3 ~/.local/share/robonix-g1/current/nx_link.py --board'+
           (' --live' if live else '')]
    proc = subprocess.Popen(cmd,stdin=subprocess.PIPE,stdout=subprocess.PIPE)
    arm = None
    try:
        previous = None
        samples = 0
        last_fresh = 0
        moving = False
        while True:
            nonce,packets,result = read(proc.stdout.fileno(),time.monotonic()+8)
            now = time.monotonic()
            if previous is not None and now - previous >= TIMEOUT:
                raise TimeoutError('stale laptop session')
            previous = now
            for packet in packets:
                data = bytearray.fromhex(packet)
                if len(data)==76 and data[0]==3:
                    # The two kernels do not share CLOCK_MONOTONIC.
                    age = time.time_ns()-struct.unpack_from('<Q',data,16)[0]
                    if not 0 <= age <= 150_000_000:
                        if moving or arm or age < 0 or age >= 250_000_000:
                            raise TimeoutError(f'stale feedback or clock skew: {age} ns')
                        print(f'dropped idle state age_ms={age / 1e6:.1f}', file=sys.stderr)
                        last_fresh = 0
                        continue
                    struct.pack_into('<Q',data,24,time.monotonic_ns()-age)
                    last_fresh = 0
                    if not any(data[4:8]):
                        last_fresh = time.monotonic_ns() - age
                        samples += 1
                    # A new SDK process starts its sequence at zero.
                    struct.pack_into('<Q', data, 8, time.monotonic_ns())
                adapter.send(data)
            if result is not None and arm:
                arm.send(str(result).encode())
                arm.close()
                arm = None
            raw = ''
            for _ in range(32):
                try:
                    data = adapter.recv(128)
                except BlockingIOError:
                    break
                if not live or time.monotonic_ns() - last_fresh > 150_000_000:
                    raise RuntimeError('unexpected command without live feedback')
                moving = validate(data)
                raw = data.hex()
            action = ''
            if not arm and select.select([arms],[],[],0)[0]:
                arm,_ = arms.accept()
                arm.settimeout(.05)
                action = arm.recv(128).decode('ascii')
                if not live or not action or time.monotonic_ns() - last_fresh > 150_000_000:
                    raise RuntimeError('arm disabled or invalid action')
            if (moving or arm) and time.monotonic_ns() - last_fresh > 150_000_000:
                raise TimeoutError('lost feedback during operation')
            if probe and samples >= 50:
                write(proc.stdin.fileno(), [nonce, None, ''])
                return
            write(proc.stdin.fileno(),[nonce,raw,action])
    finally:
        proc.stdin.close()
        if not probe:
            proc.terminate()
        proc.wait(timeout=4)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--board',action='store_true')
    parser.add_argument('--socket')
    parser.add_argument('--live',action='store_true')
    args = parser.parse_args()
    if args.live and not args.board and (os.getenv('G1_NX_MODE'), os.getenv('G1_NX_CONFIRM')) != ('manual', 'MANUAL'):
        parser.error('manual session confirmation required')
    if args.board:
        onboard(args.live)
    elif args.socket:
        laptop(args.socket,args.live)
    else:
        parser.error('expected --socket or --board')
