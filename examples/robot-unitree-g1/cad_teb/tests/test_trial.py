"""Replay tests for the HOLD-gated trial monitor.

The scenarios follow the field procedure recorded in CAD-TEB接入方案.md:
empty HOLD check, pressed HOLD to move, release/STOP to stop, and the data
freshness limits from the trial script.
"""

import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from control.trial import Trial


def quat(yaw):
    return Obj(x=0., y=0., z=math.sin(yaw / 2), w=math.cos(yaw / 2))


def odom(x, y, yaw=0., frame='map'):
    return Obj(
        header=Obj(frame_id=frame),
        pose=Obj(pose=Obj(
            position=Obj(x=x, y=y, z=0.),
            orientation=quat(yaw),
        )),
    )


def goal(x, y, yaw=0., stamp=1000.0, frame='map'):
    return Obj(
        header=Obj(frame_id=frame, stamp=Obj(sec=stamp, nanosec=0)),
        pose=Obj(position=Obj(x=x, y=y, z=0.), orientation=quat(yaw)),
    )


def path(points, frame='map'):
    return Obj(
        header=Obj(frame_id=frame),
        poses=[Obj(pose=Obj(position=Obj(x=x, y=y, z=0.))) for x, y in points],
    )


def twist(x=0., y=0., w=0.):
    return Obj(linear=Obj(x=x, y=y), angular=Obj(z=w))


def scan(ranges=None, frame='livox_frame'):
    return Obj(header=Obj(frame_id=frame), ranges=ranges or [1.0] * 384)


class Sim:
    """Drive Trial at 20 Hz with a fake clock and recorded outputs."""

    def __init__(self):
        self.time = 0.
        self.sent = []
        self.cancelled = 0
        self.logs = []
        self.counts = {'/lab_trial/cmd_vel_pause': 1, '/lab_preview/cmd_vel': 1}
        self.temperature = 45000
        self.cancel_service_ready = True
        self.hold_down = False
        self.pose = (0., 0., 0.)
        self.cmd = (0.2, 0., 0.)
        self.scan = scan()
        self.quality = .99
        self.trial = Trial(
            clock=lambda: self.time,
            send=self._send,
            cancel=self._cancel,
            cancel_ready=lambda: self.cancel_service_ready,
            count_publishers=lambda topic: self.counts.get(topic, 0),
            clear_segment=lambda start, goal: True,
            temperature=lambda: self.temperature,
            log=lambda *args: self.logs.append(args),
            wall_clock=lambda: 1000.0,
        )

    def _send(self, x, y, w):
        self.sent.append((x, y, w))
        return 0

    def _cancel(self):
        self.cancelled += 1
        self.trial.cancel_result(True)

    def feed(self, kinds=('pose', 'hold', 'quality', 'scan', 'cmd')):
        if 'pose' in kinds:
            self.trial.receive('pose', odom(*self.pose))
        if 'hold' in kinds:
            self.trial.receive('hold', Obj(data=not self.hold_down))
        if 'quality' in kinds:
            self.trial.receive('quality', Obj(data=self.quality))
        if 'scan' in kinds:
            self.trial.receive('scan', self.scan)
        if 'cmd' in kinds:
            self.trial.receive('cmd', twist(*self.cmd))

    def advance(self, seconds, tick=True, kinds=('pose', 'hold', 'quality', 'scan', 'cmd')):
        for _ in range(round(seconds / .05)):
            self.time += .05
            self.feed(kinds)
            if tick:
                self.trial.tick()


def checked():
    sim = Sim()
    sim.advance(.3)
    sim.hold_down = True
    sim.advance(.6)
    sim.hold_down = False
    sim.advance(.05)
    assert sim.trial.checked
    return sim


def armed():
    sim = checked()
    sim.trial.receive('goal', goal(.6, 0.))
    sim.trial.receive('path', path([(0., 0.), (.3, 0.), (.6, 0.)]))
    sim.advance(.05, tick=False)
    assert sim.trial.armed
    return sim


def activated():
    sim = armed()
    sim.hold_down = True
    sim.advance(.05)
    assert sim.trial.active
    return sim


class TestTrial(unittest.TestCase):
    def test_preflight_requires_fresh_streams_and_released_hold(self):
        sim = Sim()
        self.assertEqual(sim.trial.preflight_issue(), '定位未稳定')
        sim.advance(.3)
        self.assertIsNone(sim.trial.preflight_issue())
        sim.hold_down = True
        sim.advance(.05)
        self.assertEqual(sim.trial.preflight_issue(), 'HOLD 未松开')

    def test_button_check_needs_release_between_045_and_4s(self):
        sim = Sim()
        sim.advance(.3)
        sim.hold_down = True
        sim.advance(.3)
        sim.hold_down = False
        sim.advance(.05)
        self.assertFalse(sim.trial.checked)
        sim.hold_down = True
        sim.advance(.6)
        sim.hold_down = False
        sim.advance(.05)
        self.assertTrue(sim.trial.checked)
        self.assertEqual(sim.trial.status_text(), '空测通过，请点目标')

    def test_goal_and_path_arm_then_hold_down_starts_motion(self):
        sim = armed()
        self.assertEqual(sim.sent, [])
        self.assertEqual(sim.trial.status_text(), '目标已接收，确认路径后按住 HOLD')
        sim.hold_down = True
        sim.advance(.05)
        self.assertTrue(sim.trial.active)
        self.assertEqual(sim.sent[-1], (.2, 0., 0.))
        self.assertEqual(sim.trial.status_text(), '跟随规划，松手停车')
        self.assertIn(('hold down',), sim.logs)

    def test_path_end_mismatch_does_not_arm(self):
        for points in ([(0., 0.), (.5, 0.)], [(.5, 0.), (.6, 0.)]):
            sim = checked()
            sim.trial.receive('goal', goal(.6, 0.))
            sim.trial.receive('path', path(points))
            self.assertFalse(sim.trial.armed)
            sim.advance(.05, tick=False)
            sim.hold_down = True
            sim.advance(.05)
            self.assertFalse(sim.trial.active)
            self.assertEqual(sim.sent, [])

    def test_release_stops_and_sends_zero(self):
        sim = activated()
        sim.hold_down = False
        sim.advance(.05)
        self.assertFalse(sim.trial.active)
        self.assertEqual(sim.trial.reason_text, '已松手')
        self.assertEqual(sim.sent[-1], (0., 0., 0.))
        self.assertEqual(sim.cancelled, 1)
        sent = len(sim.sent)
        sim.advance(.1)
        self.assertEqual(len(sim.sent), sent)

    def test_failed_zero_latches_even_if_cancel_succeeds(self):
        sim = activated()
        sim.trial.send = lambda *args: 1
        sim.hold_down = False
        sim.advance(.05)
        self.assertIn('零速', sim.trial.status_text())
        self.assertEqual(sim.cancelled, 1)
        sim.trial.receive('goal', goal(.6, 0.))
        sim.trial.receive('path', path([(0., 0.), (.6, 0.)]))
        self.assertFalse(sim.trial.armed)
        self.assertFalse(sim.trial.ready)

    def test_cancel_pending_rejected_or_late(self):
        for delay, accepted in ((.1, True), (.1, False), (1.1, True)):
            sim = activated()
            sim.trial.cancel = lambda: None
            sim.hold_down = False
            sim.advance(.05)
            sim.trial.receive('goal', goal(.6, 0.))
            self.assertNotIn('goal', sim.trial.value)
            sim.advance(delay)
            sim.trial.cancel_result(accepted)
            self.assertEqual(bool(sim.trial.fault), not accepted or delay >= 1.)

    def test_stale_data_times_out(self):
        sim = activated()
        sim.time += .5
        sim.trial.tick()
        self.assertFalse(sim.trial.active)
        self.assertEqual(sim.trial.reason_text, '超时或数据中断')
        self.assertEqual(sim.sent[-1], (0., 0., 0.))
        self.assertEqual(sim.cancelled, 1)

    def test_six_second_limit(self):
        sim = activated()
        sim.advance(6.1)
        self.assertFalse(sim.trial.active)
        self.assertEqual(sim.trial.reason_text, '单次 6 秒到时')
        self.assertEqual(sim.sent[-1], (0., 0., 0.))

    def test_scan_and_quality_limits_stop(self):
        for attribute, value, reason in (
            ('scan', scan(frame='map'), '近障或扫描异常'),
            ('scan', scan(ranges=[0.1] * 384), '近障或扫描异常'),
            ('quality', .5, 'data'),
        ):
            sim = activated()
            setattr(sim, attribute, value)
            sim.advance(.05)
            self.assertFalse(sim.trial.active)
            self.assertEqual(sim.trial.reason_text, reason)
            self.assertEqual(sim.sent[-1], (0., 0., 0.))

    def test_temperature_and_invalid_pose_stop(self):
        sim = activated()
        sim.temperature = 90000
        sim.advance(.05)
        self.assertFalse(sim.trial.active)
        self.assertEqual(sim.trial.reason_text, '温度保护')

        sim = activated()
        sim.trial.receive('pose', odom(0., 0., frame='odom'))
        self.assertFalse(sim.trial.active)
        self.assertEqual(sim.trial.reason_text, '定位无效')
        self.assertEqual(sim.sent[-1], (0., 0., 0.))

    def test_publishers_and_cancel_service_are_checked(self):
        sim = activated()
        sim.counts['/lab_preview/cmd_vel'] = 2
        sim.advance(.05)
        self.assertFalse(sim.trial.active)
        self.assertEqual(sim.trial.reason_text, 'publishers')

        sim = activated()
        sim.cancel_service_ready = False
        sim.advance(.05)
        self.assertFalse(sim.trial.active)
        self.assertEqual(sim.trial.reason_text, 'data')
        self.assertEqual(sim.cancelled, 0)

    def test_pose_jump_stops(self):
        sim = activated()
        sim.pose = (.5, 0., 0.)
        sim.advance(.05)
        self.assertFalse(sim.trial.active)
        self.assertEqual(sim.trial.reason_text, '定位突跳')
        self.assertEqual(sim.sent[-1], (0., 0., 0.))

    def test_goal_change_and_new_path_stop_active_run(self):
        sim = activated()
        sim.trial.receive('goal', goal(.7, 0.))
        self.assertFalse(sim.trial.active)
        self.assertEqual(sim.trial.reason_text, '目标已变更')

        sim = activated()
        sim.trial.receive('path', path([(0., 0.), (.6, 0.)]))
        self.assertFalse(sim.trial.active)
        self.assertEqual(sim.trial.reason_text, '路径更新')

    def test_shutdown_sends_zero_and_idle_shutdown_sends_nothing(self):
        sim = activated()
        sim.trial.shutdown()
        self.assertFalse(sim.trial.active)
        self.assertEqual(sim.sent[-1], (0., 0., 0.))
        self.assertEqual(sim.cancelled, 1)
        sent = len(sim.sent)
        sim.advance(.2)
        self.assertEqual(len(sim.sent), sent)

        sim = Sim()
        sim.advance(.3)
        sim.trial.shutdown()
        self.assertEqual(sim.sent, [])
        self.assertEqual(sim.cancelled, 0)

    def test_static_clearance_before_and_during_motion(self):
        sim = checked()
        sim.trial.clear_segment = lambda start, goal: False
        sim.trial.receive('goal', goal(.6, 0.))
        sim.trial.receive('path', path([(0., 0.), (.6, 0.)]))
        self.assertFalse(sim.trial.armed)
        sim = activated()
        sim.trial.clear_segment = lambda start, goal: False
        sim.advance(.05)
        self.assertFalse(sim.trial.active)
        self.assertEqual(sim.sent[-1], (0., 0., 0.))

    def test_stale_goal_stamp_is_rejected(self):
        sim = checked()
        sim.trial.receive('goal', goal(.6, 0., stamp=900.0))
        self.assertNotIn('goal', sim.trial.value)


if __name__ == '__main__':
    unittest.main()
