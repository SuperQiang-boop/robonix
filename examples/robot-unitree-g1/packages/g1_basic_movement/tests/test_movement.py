"""Exercise the real skill callbacks without a ROS node or a hardware publisher."""
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from g1_basic_movement import main as skill


class MovementTests(unittest.TestCase):
    def setUp(self):
        self.pub = Mock()
        self.pub.get_subscription_count.return_value = 1
        sec, ns = divmod(time.time_ns(), 1_000_000_000)
        stamp = SimpleNamespace(sec=sec, nanosec=ns)
        header = SimpleNamespace(frame_id="livox_frame", stamp=stamp)
        self.scan = SimpleNamespace(header=header, ranges=[.65] * 384)
        state = patch.multiple(skill, _node=Mock(), _pub=self.pub, _scan=self.scan)
        state.start()
        self.addCleanup(state.stop)

    def request(self, vx=.1, duration=.1):
        return skill.move(skill.Move_Request(vx=vx, duration_s=duration)).accepted

    def test_refuse_invalid_inputs(self):
        for v, t in [(.4, .1), (.1, 5), (float("nan"), .1)]:
            self.assertFalse(self.request(v, t))
        self.scan.ranges[0] = .49
        self.assertFalse(self.request())
        self.scan.ranges[0] = .65
        self.scan.header.stamp.sec -= 1
        self.assertFalse(self.request())
        self.pub.publish.assert_not_called()

    def test_stop_on_obstacle(self):
        def obstacle(_):
            self.scan.ranges[1] = .4

        with patch.object(skill.time, "sleep", side_effect=obstacle):
            self.assertFalse(self.request(duration=.5))
        self.assertEqual([c.args[0].linear.x for c in self.pub.publish.call_args_list], [.1, 0.])

    def test_end_with_zero(self):
        self.assertTrue(self.request())
        self.assertEqual(self.pub.publish.call_args.args[0].linear.x, 0.)
