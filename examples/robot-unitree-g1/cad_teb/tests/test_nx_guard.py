import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

from control.nx_guard import fresh


class HeartbeatTest(unittest.TestCase):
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
