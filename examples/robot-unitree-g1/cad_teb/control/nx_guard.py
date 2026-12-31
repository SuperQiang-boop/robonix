"""Keep STOP available without polling the operator over Wi-Fi while idle."""
import logging
import os
from pathlib import Path
import secrets
import select
import subprocess
import sys
import threading
import time

PULSE = Path('/tmp/g1-navigation.pulse')
EXPIRY = .22
LINK_TIMEOUT = 3.
STANDBY = b'S' * 32 + b'\n'
REQUEST = PULSE.with_suffix('.request')


def fresh(path, *, since=0.):
    try:
        stamp = float(path.read_text())
        return stamp >= since and 0 <= time.monotonic()-stamp < EXPIRY
    except (OSError, ValueError):
        return False


def guard(path=PULSE, request=None):
    # Expire from challenge issuance, even when responses queue in the transport.
    path.unlink(missing_ok=True)
    ready_path = path.with_suffix('.ready')
    if request is not None:
        ready_path.unlink(missing_ok=True)
    previous = None
    idle = False
    try:
        while True:
            if request is not None and not request.exists():
                if not idle:
                    path.unlink(missing_ok=True)
                    previous = None
                    idle = True
                    ready_path.write_text(secrets.token_hex(16))
                    logging.info('NX idle: no motion permit')
                    sys.stdout.buffer.write(STANDBY)
                    sys.stdout.buffer.flush()
                if select.select([sys.stdin], [], [], .025)[0]:
                    logging.info('STOP stream closed while idle')
                    break
                continue
            idle = False
            start = time.monotonic()
            challenge = secrets.token_hex(16) + '\n'
            print(challenge, end='', flush=True)
            deadline = start + LINK_TIMEOUT
            ready = select.select([sys.stdin], [], [], .17)[0]
            if not ready:
                path.unlink(missing_ok=True)
                logging.warning('NX response timeout, motion permit removed')
                if request is None or not select.select(
                        [sys.stdin], [], [], max(0., deadline-time.monotonic()))[0]:
                    logging.error('NX heartbeat timeout')
                    break
            reply = sys.stdin.readline()
            now = time.monotonic()
            rtt = now-start
            if reply != challenge or now >= deadline:
                logging.error('NX invalid or late reply bytes=%d rtt=%.1f ms', len(reply), rtt*1000)
                break
            gap = now-previous if previous is not None else rtt
            if not ready or rtt >= .17 or gap >= EXPIRY:
                path.unlink(missing_ok=True)
                logging.warning('NX pulse gap %.1f ms, waiting for idle', gap*1000)
                if request is None:
                    break
                # A late echo cannot renew the old task, even if Wi-Fi recovers.
                while request.exists() and time.monotonic() < deadline:
                    time.sleep(.01)
                if time.monotonic() >= deadline:
                    logging.error('NX did not return to idle within %.1f s', LINK_TIMEOUT)
                    break
                previous = None
                continue
            if previous is None or rtt > .10:
                logging.info('NX heartbeat rtt=%.1f ms', rtt*1000)
            previous = start
            tmp = path.with_suffix('.new')
            tmp.write_text(str(start))
            tmp.replace(path)
            # Count the round trip toward the period so slow replies add no extra delay.
            delay = start + .03 - time.monotonic()
            if delay > 0:
                time.sleep(delay)
    finally:
        path.unlink(missing_ok=True)
        if request is not None:
            ready_path.unlink(missing_ok=True)
        logging.info('NX pulse removed')


class Heartbeat:
    def __init__(self, proc, relay=None):
        self.proc = proc
        self.relay = relay
        self.stop = threading.Event()
        self.gui_at = time.monotonic()
        self.connected = False
        self.idle = False

    def run(self):
        last = time.monotonic()
        count = 0
        data = bytearray()
        try:
            while not self.stop.is_set():
                readable = select.select([self.proc.stdout], [], [], .025)[0]
                now = time.monotonic()
                if not self.idle and now-self.gui_at >= EXPIRY:
                    logging.error('STOP UI unresponsive %.1f ms', (now-self.gui_at)*1000)
                    break
                if self.relay and not self.relay.exists():
                    logging.error('sensor relay disconnected')
                    break
                if not self.idle and now-last >= (LINK_TIMEOUT if count else 6):
                    logging.error('challenge timeout gap=%.1f ms', (now-last)*1000)
                    break
                if not readable:
                    continue
                chunk = os.read(self.proc.stdout.fileno(), 33-len(data))
                data.extend(chunk)
                if chunk and len(data) < 33:
                    continue
                if not chunk or not data.endswith(b'\n'):
                    logging.error('SSH heartbeat ended bytes=%d gap=%.1f ms', len(data), (now-last)*1000)
                    break
                if self.stop.is_set():
                    break
                if data == STANDBY:
                    self.idle = True
                    self.connected = True
                    data.clear()
                    logging.info('STOP connected, idle monitoring suspended')
                    continue
                if time.monotonic()-self.gui_at >= EXPIRY:
                    logging.error("STOP UI unavailable on motion request")
                    break
                if self.idle:
                    self.idle = False
                    count = 0
                    last = now
                    logging.info('navigation requested, checking active link')
                self.proc.stdin.write(data)
                data.clear()
                count += 1
                if count == 2:
                    self.connected = True
                    logging.info('heartbeat confirmed')
                if count > 1 and now-last > .12:
                    logging.info('challenge gap=%.1f ms', (now-last)*1000)
                last = now
        except (OSError, ValueError):
            logging.exception('heartbeat transport failed')
        finally:
            self.stop.set()
            self.proc.stdin.close()
            logging.info('heartbeat locked after %d replies', count)


def panel():
    import tkinter as tk

    root = tk.Tk()
    root.title('G1 语义导航')
    root.attributes('-topmost', True)
    status = tk.StringVar(value='等待 NX')
    tk.Label(root, textvariable=status).pack()
    def stop(reason):
        heartbeat.stop.set()
        logging.info('operator %s', reason)
        root.quit()

    tk.Button(root, text='STOP 停车', bg='#bb2020', fg='white', font=('', 24, 'bold'),
              width=14, command=lambda: stop('STOP')).pack()
    root.protocol('WM_DELETE_WINDOW', lambda: stop('close'))
    owner = os.environ['G1_SESSION']
    if len(owner) != 32 or any(c not in '0123456789abcdef' for c in owner):
        raise ValueError('invalid session')
    remote = (f'id=$(docker ps -q --filter name=^/g1-robonix-core$ --filter label=g1.session={owner}); '
              'test -n "$id" && exec docker exec -i "$id" python3 -u cad_teb/control/nx_guard.py nx')
    logging.info('starting dedicated heartbeat SSH')
    proc = subprocess.Popen(['ssh', '-F', os.environ['G1_WIFI_SSH'], '-S', 'none', '-o', 'ControlMaster=no',
        os.environ['NX_HOST'], remote],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
    relay = os.getenv('G1_RELAY_MARKER')
    heartbeat = Heartbeat(proc, Path(relay) if relay else None)
    worker = threading.Thread(target=heartbeat.run, daemon=True)
    worker.start()
    received = False
    idle_deadline = None

    task = None
    target = tk.Entry(root, width=22, font=('', 14))
    tk.Label(root, text='输入区域、地标或物体名称').pack()
    target.pack()

    def submit():
        nonlocal task
        name = target.get().strip()
        if not name or task or not received or heartbeat.stop.is_set():
            return
        start.config(state='disabled')
        target.delete(0, tk.END)
        status.set('正在请求导航 · ' + name)
        task = subprocess.Popen([sys.executable, 'semantic_goal.py', name])

    start = tk.Button(root, text='开始实机导航', state='disabled', command=submit)
    start.pack(fill='x')

    def check():
        nonlocal task, received, idle_deadline
        heartbeat.gui_at = time.monotonic()
        if heartbeat.stop.is_set():
            root.quit()
            return
        if heartbeat.connected and not received:
            status.set('STOP 已连接 · 关闭窗口即停车')
            start.config(state='normal')
            received = True
        elif proc.poll() is not None:
            logging.error('SSH exited rc=%s', proc.returncode)
            root.quit()
            return
        if task and task.poll() is not None:
            if task.returncode == 3 and not heartbeat.idle:
                # The NX idle notification can follow the terminal RPC response.
                if idle_deadline is None:
                    idle_deadline = time.monotonic() + LINK_TIMEOUT
                if time.monotonic() < idle_deadline:
                    root.after(30, check)
                    return
            if task.returncode == 3 and heartbeat.idle:
                logging.info('goal rejected or finished without arrival, NX idle')
                status.set('未到达 · 可重新选择目标')
            elif task.returncode == 0:
                status.set('已到达 · 等待新目标')
            else:
                logging.error('navigation outcome uncertain or NX not idle, closing STOP link')
                root.quit()
                return
            task = None
            idle_deadline = None
            start.config(state='normal')
        root.after(30, check)

    try:
        check()
        root.mainloop()
    finally:
        heartbeat.stop.set()
        if task and task.poll() is None:
            task.terminate()
        worker.join(.1)
        try:
            proc.wait(timeout=.5)
        except subprocess.TimeoutExpired:
            proc.terminate()
            proc.wait(timeout=3)
        logging.info('STOP window closed ssh_rc=%s', proc.returncode)


if __name__ == '__main__':
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(message)s')
    if sys.argv[1:] == ['nx']:
        guard(request=REQUEST if os.getenv("G1_LAPTOP_PROXY") == "1" else None)
    else:
        panel()
