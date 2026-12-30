"""Replay tests ported from logs/free-USk3tC/test-pivot.py.

The recorded poses, goals and planner commands are kept unchanged so a change
to the steering logic has to satisfy the same cases as the field trial.
"""

import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from control.steering import Steering

OLD = (.5, 0., .942018918)


def pose(x, y, degrees):
    a = math.radians(degrees) / 2
    return Obj(
        position=Obj(x=x, y=y),
        orientation=Obj(w=math.cos(a), z=math.sin(a), x=0., y=0.),
    )


class TestSteering(unittest.TestCase):
    def test_turn_threshold_and_hysteresis(self):
        for sign in (-1, 1):
            ctrl = Steering()
            target = pose(1., 0., 0.)
            for angle in (26, 14, 8.1):
                out = ctrl.update(pose(0., 0., -sign*angle), target, OLD, 0., 0., 0.)
                self.assertEqual(out, (0., 0., sign*.30))
            aligned = pose(0., 0., -sign*7.9)
            self.assertEqual(ctrl.update(aligned, target, OLD, 1., 1., 1.), (0., 0., 0.))
            self.assertGreater(ctrl.update(aligned, target, OLD, 1.3, 1.3, 1.3)[0], 0.)
            self.assertGreater(ctrl.update(pose(0., 0., -sign*14), target, OLD, 2., 2., 2.)[0], 0.)

    def test_replay_first_command(self):
        p = pose(-5.816, 1.880, -70.323)
        g = pose(-6.567438, 2.249406, -133)
        ctrl = Steering()
        self.assertEqual(ctrl.update(p, g, OLD, 0, 0, 0), (0., 0., -.30))
        self.assertIsInstance(ctrl.update(pose(-5.648, 1.702, -50.892), g, OLD, 1, 1, 1), str)

    def test_turn_settle_limits_and_divergence(self):
        for i in [-1, 1]:
            c = Steering()
            g = pose(0., i, 0)
            for angle in [0, 25, 60, 70, 74.9]:
                self.assertEqual(c.update(pose(0, 0, i * angle), g, OLD, 0, 0, 0), (0., 0., i * .30))
            p = pose(0, 0, i * 85)
            self.assertEqual(c.update(p, g, OLD, 1, 1, 1), (0., 0., 0.))
            self.assertEqual(c.update(p, g, OLD, 1.4, 1.4, 1.1), (0., 0., 0.))
            x, w = c.update(p, g, OLD, 1.5, 1.4, 1.4)[::2]
            self.assertTrue(0 < x <= .25 and abs(w) <= .25)
            self.assertTrue(math.isclose(w / x, OLD[2] / OLD[0]))
            self.assertEqual(c.update(pose(0, -i * .1, i * 85), g, OLD, 2, 2, 2), (0., 0., 0.))
            self.assertIsInstance(c.update(pose(0, -i * .1, i * 85), g, OLD, 2.4, 2.4, 2.4), str)
        self.assertEqual(Steering().update(pose(0, 0, 0), pose(1, 0, 0), (.5, 0., 0.), 0, 0, 0), (.25, 0., 0.))

    def test_replay_recorded_attempts(self):
        cases = [
            ([(-5.931, 1.851, -43.75), (-5.906, 1.873, -42.12), (-5.918, 1.872, -43.6)],
             (-6.13164, 2.0702), 1),
            ([(-5.920, 1.864, -43.56), (-5.909, 1.916, -59.46), (-5.841, 2.023, -89.37),
              (-5.868, 2.016, -93.)], (-6.78028, 2.16992), -1),
        ]
        for points, target, sign in cases:
            c = Steering()
            for x, y, h in points:
                self.assertEqual(c.update(pose(x, y, h), pose(*target, 0), OLD, 0, 0, 0),
                                 (0., 0., sign * .30))

    def test_bearing_wrap_heading_wrap_reversal_and_bounded_displacement(self):
        for sign in [-1, 1]:
            c = Steering()
            for k in range(130):
                h = sign * (170 + k * 1.4)
                bearing = sign * (-11 if k % 2 == 0 else -9)
                g = pose(math.cos(math.radians(bearing)), math.sin(math.radians(bearing)), 0)
                r = c.update(pose(0, 0, (h + 180) % 360 - 180), g, OLD, k, k, k)
                if k < 116:
                    self.assertEqual(r, (0., 0., sign * .30), k)
                if r == (0., 0., 0.):
                    break
            else:
                raise AssertionError('no alignment')

            c = Steering()
            g = pose(-1, sign * .001, 0)
            c.update(pose(0, 0, 0), g, OLD, 0, 0, 0)
            self.assertEqual(c.update(pose(0, 0, -sign * 11), g, OLD, 1, 1, 1), '实际航向反转')
            for angle in [0, 10, 50]:
                c = Steering()
                c.update(pose(0, 0, 0), g, OLD, 0, 0, 0)
                self.assertEqual(c.allowance, .60)
                self.assertEqual(c.update(pose(-.60, 0, angle * sign), g, OLD, 1, 1, 1),
                                 (0., 0., sign * .30))
                self.assertEqual(c.update(pose(-.601, 0, angle * sign), g, OLD, 2, 2, 2), '转向位移超限')
            c = Steering()
            c.update(pose(0, 0, 0), g, OLD, 0, 0, 0)
            for shift, angle in [(.2237, 46.55), (.267, 49.4), (.30, 55)]:
                self.assertEqual(c.update(pose(0, shift, angle * sign), g, OLD, 1, 1, 1),
                                 (0., 0., sign * .30))
            c = Steering()
            c.update(pose(0, 0, 0), g, OLD, 0, 0, 0)
            for k in range(1, 13):
                self.assertEqual(c.update(pose(-k / 25, 0, 10 * k * sign), g, OLD, k, k, k),
                                 (0., 0., sign * .30))
            self.assertEqual(c.allowance, .60)
            self.assertEqual(c.update(pose(-.60, 0, 130 * sign), g, OLD, 13, 13, 13),
                             (0., 0., sign * .30))
            self.assertEqual(c.allowance, .60)
            self.assertEqual(c.update(pose(-.601, 0, 131 * sign), g, OLD, 14, 14, 14), '转向位移超限')

    def test_turn_without_distance_check_reset_pause_and_cancel(self):
        c = Steering()
        g = pose(1, 0, 0)
        self.assertTrue(c.update(pose(0, 0, 0), g, OLD, 0, 0, 0)[0] > 0)
        self.assertEqual(c.update(pose(-.09, 0, 0), g, OLD, .1, .1, .1), (0., 0., 0.))
        for t, x in [(1, -.1), (2, -.2), (3, -.3)]:
            self.assertEqual(c.update(pose(x, 0, 90), g, OLD, t, t, t), (0., 0., -.30))
        self.assertEqual(c.update(pose(-.3, 0, 0), g, OLD, 4, 4, 4), (0., 0., 0.))
        self.assertTrue(c.update(pose(-.31, 0, 0), g, OLD, 4.3, 4.3, 4.3)[0] > 0)
        self.assertEqual(c.best, 1.31)
        self.assertIsNone(c.away)
        self.assertEqual(c.update(pose(-.40, 0, 0), g, OLD, 5, 5, 5), (0., 0., 0.))
        self.assertEqual(c.update(pose(-.40, 0, 0), g, OLD, 5.4, 5.4, 5.4), '距离持续增加，已取消')
        self.assertEqual(c.update(pose(-.48, 0, 0), g, OLD, 5.5, 5.5, 5.5), '距离持续增加，已取消')


if __name__ == '__main__':
    unittest.main()
