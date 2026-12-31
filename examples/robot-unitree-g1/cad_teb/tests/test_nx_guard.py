import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

from control.nx_guard import fresh
from semantic_goal import goal_rejected, task_exit_code


class PanelTest(unittest.TestCase):
    def test_planning_rejection_excludes_transport_errors(self):
        prefix = "navigation rejected landmark 'A': "
        self.assertTrue(goal_rejected(prefix + 'no path'))
        self.assertTrue(goal_rejected(prefix + 'goal outside traversable area'))
        self.assertFalse(goal_rejected(prefix + 'NX unavailable (UNAVAILABLE)'))
        self.assertFalse(goal_rejected(prefix + 'RK3588 timeout; query status before retrying'))

    def test_only_confirmed_terminal_tasks_allow_retry(self):
        status = dict(known=True, detail='{"remote_terminal":true,"single_flight_busy":false}')
        for state, code in [('FAILED', 3), ('CANCELED', 3), ('SUCCEEDED', 0), ('UNKNOWN', 1)]:
            self.assertEqual(task_exit_code(dict(status, state=state)), code)
        self.assertEqual(task_exit_code(dict(known=False)), 1)
        self.assertEqual(task_exit_code(dict(state='FAILED', known=True,
            detail='{"remote_terminal":false,"single_flight_busy":true}')), 1)


class HeartbeatTest(unittest.TestCase):
    def test_slow_reply_does_not_add_an_extra_period(self):
        from unittest.mock import patch
        from control import nx_guard

        with tempfile.TemporaryDirectory() as directory:
            pulse = Path(directory)/'pulse'
            with patch.object(nx_guard, 'time') as clock, patch.object(nx_guard, 'sys') as io, \
                    patch.object(nx_guard.select, 'select', return_value=([1], [], [])), \
                    patch.object(nx_guard.secrets, 'token_hex', return_value='challenge'), \
                    patch('builtins.print'):
                clock.monotonic.side_effect = [0., .15, .15, .15, .21, .21, .22, .23]
                io.stdin.readline.side_effect = ['challenge\n', 'challenge\n', '']
                nx_guard.guard(pulse)
                clock.sleep.assert_not_called()
                self.assertEqual(io.stdin.readline.call_count, 3)
                self.assertFalse(pulse.exists())

    def test_silence_and_delayed_echo_latch_stop(self):
        with tempfile.TemporaryDirectory() as directory:
            pulse = Path(directory)/'pulse'
            with subprocess.Popen([sys.executable, '-c',
                    'from control.nx_guard import guard, Path, sys; guard(Path(sys.argv[1]))',
                    str(pulse)], stdin=subprocess.PIPE, stdout=subprocess.PIPE) as child:
                child.stdin.write(child.stdout.readline())
                child.stdin.flush()
                stale = child.stdout.readline()
                self.assertTrue(fresh(pulse))
                child.wait(timeout=2)
                self.assertFalse(fresh(pulse))
                self.assertTrue(stale)

    def test_old_or_future_pulse_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            pulse = Path(directory)/'pulse'
            for offset in (-.25, 1):
                pulse.write_text(str(time.monotonic()+offset))
                self.assertFalse(fresh(pulse))

    def test_session_falls_back_to_read_only_after_link_loss(self):
        script = Path(__file__).resolve().parents[1]/'scripts/nx-session.sh'
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            scripts = root/'cad_teb/scripts'
            scripts.mkdir(parents=True)
            (root/'logs').mkdir()
            (root/'cad_teb/deployment.py').write_text('')
            (scripts/'wifi-relay.sh').write_text('exec sleep 8')
            (scripts/'nx-core.sh').write_text("""
echo "${G1_NX_CONFIRM:-readonly}" >>boots
if [[ -n ${G1_NX_CONFIRM:-} ]]; then
    touch "$1/ready"
    exit 1
fi
exit 1
""")
            # No real SSH, Docker, ROS, or GUI process may run in this test.
            stub = """
set -e
log=$PWD/logs
auto=true
reuse=false
DISPLAY=
ssh() { if [[ "$*" == *'cat /tmp/g1-planner-mode'* ]]; then echo 0; fi; return 0; }
sleep() { :; }
source "$1"
"""
            result = subprocess.run(['bash', '-c', stub, 'test', str(script)], cwd=root,
                                    text=True, input='AUTO\n', timeout=10, capture_output=True)
            self.assertEqual(result.returncode, 1, result.stderr)
            self.assertEqual((root/'boots').read_text().splitlines(), ['AUTO', 'readonly'])

    def test_reuse_sensors_without_planner(self):
        script = Path(__file__).resolve().parents[1]/'scripts/nx-session.sh'
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            scripts = root/'cad_teb/scripts'
            scripts.mkdir(parents=True)
            (root/'logs').mkdir()
            (scripts/'board.sh').write_text('echo "$1" >planner')
            (scripts/'wifi-relay.sh').write_text('exit 1')
            stub = """
set -e
log=$PWD/logs
auto=true
reuse=true
planner=nx-auto
DISPLAY=
ssh() {
    case "$*" in
        *pkill*) exit 42 ;;
        *g1-planner-mode*) echo missing ;;
    esac
}
sleep() { wait "$board"; exit 0; }
source "$1"
"""
            result = subprocess.run(['bash', '-c', stub, 'test', str(script)], cwd=root,
                                    timeout=5, capture_output=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual((root/'planner').read_text().strip(), 'nx-auto')

    def test_worker_latches_stop_on_relay_loss_or_frozen_ui(self):
        import threading
        from control.nx_guard import Heartbeat
        for reason in ('relay', 'ui', 'operator'):
            with self.subTest(reason=reason), tempfile.TemporaryDirectory() as directory:
                relay = Path(directory)/'relay'
                relay.touch()
                pulse = Path(directory)/'pulse'
                with subprocess.Popen([sys.executable, '-u', '-c',
                        'from control.nx_guard import guard, Path, sys; guard(Path(sys.argv[1]))',
                        str(pulse)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0) as child:
                    hb = Heartbeat(child, relay)
                    worker = threading.Thread(target=hb.run, daemon=True)
                    worker.start()
                    deadline = time.monotonic()+2
                    while not hb.connected and time.monotonic() < deadline:
                        hb.gui_at = time.monotonic()
                        time.sleep(.01)
                    self.assertTrue(hb.connected)
                    self.assertTrue(fresh(pulse))
                    if reason == 'relay':
                        relay.unlink()
                    if reason == 'operator':
                        hb.stop.set()
                    worker.join(timeout=1)
                    self.assertTrue(hb.stop.is_set())
                    child.wait(timeout=1)
                    relay.touch()
                    self.assertFalse(pulse.exists())
                    self.assertFalse(worker.is_alive())

    def test_relay_restart_keeps_same_laptop_process(self):
        script = Path(__file__).resolve().parents[1]/'scripts/nx-session.sh'
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            scripts = root/'cad_teb/scripts'
            scripts.mkdir(parents=True)
            (root/'logs').mkdir()
            (root/'cad_teb/deployment.py').write_text('')
            (scripts/'wifi-relay.sh').write_text("""
if [[ -f boots ]]; then touch recovered; exec sleep 5; fi
until [[ -f boots ]]; do sleep .01; done
""")
            (scripts/'nx-core.sh').write_text("""
echo $$ >>boots
until [[ -f recovered ]]; do sleep .01; done
[[ ! -f $G1_RELAY_MARKER ]] && echo locked >>boots
exit 1
""")
            stub = """
set -e
log=$PWD/logs
auto=true
reuse=false
DISPLAY=
G1_LAPTOP=1
sleep() { :; }
source "$1"
"""
            result = subprocess.run(['bash', '-c', stub, 'test', str(script)], cwd=root,
                                    input='AUTO\n', text=True, timeout=6, capture_output=True)
            self.assertEqual(result.returncode, 1, result.stderr)
            lines = (root/'boots').read_text().splitlines()
            self.assertEqual(lines[1:], ['locked'])

    def test_rearm_requires_fresh_confirmation_and_keeps_core(self):
        import pexpect
        script = Path(__file__).resolve().parents[1]/'scripts/nx-motion.sh'
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root/'cad_teb/scripts').mkdir(parents=True)
            (root/'cad_teb/scripts/env.sh').write_text('cd cad_teb')
            (root/'cad_teb/control').mkdir()
            (root/'cad_teb/control/nx_guard.py').write_text(
                "import os\nwith open('../arms','a') as f: print(os.environ['SCENE_PID'],file=f)\n")
            stub = """
set -eo pipefail
log=$PWD
nxlog=$log/nx.log
echo 'NX navigation ready' >"$nxlog"
export G1_RELAY_MARKER=$log/relay-1
touch "$G1_RELAY_MARKER"
ssh() { echo 1; }
timeout() { test ! -f "$log/blocked"; }
remote=(true)
sleep() { command sleep .05; }
command sleep 15 &
core=$!
command sleep 15 &
scene=$!
export SCENE_PID=$scene
trap 'kill "$core" "$scene" 2>/dev/null || true' EXIT
source "$1"
"""
            with pexpect.spawn('/bin/bash', ['-c', stub, 'test', str(script)], cwd=root,
                               encoding='utf-8', timeout=4) as terminal:
                prompt = '重新接通请输入 AUTO'
                terminal.expect_exact(prompt)
                first = (root/'arms').read_text().splitlines()
                self.assertEqual(len(first), 1)
                terminal.sendline('no')
                terminal.expect_exact(prompt)
                (root/'blocked').touch()
                terminal.sendline('AUTO')
                terminal.expect_exact(prompt)
                self.assertEqual((root/'arms').read_text().splitlines(), first)
                (root/'blocked').unlink()
                terminal.sendline('AUTO')
                terminal.expect_exact(prompt)
                self.assertEqual((root/'arms').read_text().splitlines(), first*2)
                terminal.sendeof()
                terminal.expect(pexpect.EOF)

    def test_standby_is_silent_and_does_not_grant_motion(self):
        import select
        from control.nx_guard import STANDBY
        with tempfile.TemporaryDirectory() as directory:
            pulse = Path(directory)/'pulse'
            request = Path(directory)/'request'
            with subprocess.Popen([sys.executable, '-u', '-c',
                    'from control.nx_guard import guard, Path, sys; guard(*map(Path, sys.argv[1:]))',
                    str(pulse), str(request)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                    bufsize=0) as child:
                self.assertEqual(child.stdout.readline(), STANDBY)
                self.assertFalse(select.select([child.stdout], [], [], .45)[0])
                self.assertFalse(pulse.exists())
                since = time.monotonic()
                request.touch()
                reply = child.stdout.readline()
                self.assertNotEqual(reply, STANDBY)
                child.stdin.write(reply)
                challenge = child.stdout.readline()
                self.assertTrue(fresh(pulse, since=since))
                self.assertFalse(fresh(pulse, since=time.monotonic()))
                time.sleep(.30)
                self.assertFalse(pulse.exists())
                child.stdin.write(challenge)
                time.sleep(.06)
                self.assertFalse(pulse.exists())
                request.unlink()
                self.assertEqual(child.stdout.readline(), STANDBY)
                self.assertFalse(pulse.exists())
                request.touch()
                self.assertNotEqual(child.stdout.readline(), STANDBY)
                started = time.monotonic()
                child.wait(timeout=4)
                self.assertGreater(time.monotonic()-started, 2.9)
                self.assertFalse(pulse.exists())
