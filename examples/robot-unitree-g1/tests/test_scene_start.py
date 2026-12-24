"""Exercise Scene's ROS startup checks without connecting to a robot."""

from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from tf2_ros import TransformException

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "system/scene/scripts"))
import wait_for_mapping as gate


class SceneStartTest(unittest.TestCase):
    def setUp(self):
        self.node = Mock()
        self.grid = OccupancyGrid()
        self.grid.header.frame_id = "map"
        self.grid.info.width = self.grid.info.height = 1
        self.grid.info.resolution = 0.05
        self.grid.data = [0]
        self.tick = 0
        self.stale_at = set()
        self.missing = False

    def spin(self, node, timeout_sec):
        self.tick += 1
        if self.grid is not None:
            node.create_subscription.call_args.args[2](self.grid)

    def lookup(self, parent, child, when):
        if self.missing and parent == "map":
            raise TransformException("missing map transform")
        tf = TransformStamped()
        tf.header.stamp.sec = 9 if self.tick in self.stale_at and parent == "odom" else 10
        return tf

    def wait(self):
        self.node.get_clock.return_value.now.return_value = rclpy.time.Time.from_msg(
            rclpy.time.Time(seconds=10).to_msg()
        )
        with patch.object(gate, "TransformListener"), patch.object(gate, "Buffer") as buffer, \
                patch.object(gate, "time") as clock, patch.object(rclpy, "ok", return_value=True), \
                patch.object(rclpy, "spin_once", self.spin):
            clock.monotonic.side_effect = lambda: self.tick * 0.125
            buffer.return_value.lookup_transform.side_effect = self.lookup
            gate.wait_for_mapping(self.node, timeout=10)

    def test_no_grid(self):
        self.grid = None
        with self.assertRaisesRegex(SystemExit, "no valid /map"):
            self.wait()

    def test_unknown_grid(self):
        self.grid.data = [-1]
        with self.assertRaisesRegex(SystemExit, "no valid /map"):
            self.wait()

    def test_missing_tf(self):
        self.missing = True
        with self.assertRaisesRegex(SystemExit, "missing map transform"):
            self.wait()

    def test_stale_odom_restarts_five_second_wait(self):
        self.stale_at = {32}
        self.wait()
        self.assertEqual(self.tick, 73)
