import math
import os
from pathlib import Path
import re
import shlex
import signal
import subprocess
import sys
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
import rclpy
from geometry_msgs.msg import Transform, TransformStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Log
from sensor_msgs.msg import Imu, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import point_lio


FIELDS = [
    PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32, count=1)
    for i, name in enumerate(("x", "y", "z", "intensity"))
] + [
    PointField(name="tag", offset=16, datatype=PointField.UINT8, count=1),
    PointField(name="line", offset=17, datatype=PointField.UINT8, count=1),
    PointField(name="timestamp", offset=18, datatype=PointField.FLOAT64, count=1),
]


# Changes in forward acceleration (s, m/s²) for a 0.60 m translation.
STEPS = [(3, 0.2), (4, -0.2), (6, -0.2), (7, 0.2)]


class TestPointLio(unittest.TestCase):
    def test_livox_point_time(self):
        header = Header(frame_id="mid360_upright")
        header.stamp.sec = 1_800_000_000
        points = np.zeros(4, dtype=point_cloud2.dtype_from_fields(FIELDS))
        points["timestamp"] = header.stamp.sec * 1e9 + np.array(
            [0, 7_000_000, 35_000_000, 98_000_000], dtype=float
        )
        points["line"] = [0, 1, 2, 3]
        points["tag"][0] = 0x20
        msg = point_cloud2.create_cloud(header, FIELDS, points)
        cloud = point_lio.convert_cloud(msg)
        self.assertEqual(cloud.header, header)
        converted = point_cloud2.read_points(cloud)
        np.testing.assert_allclose(converted["time"], [7, 35, 98], atol=0.001)
        np.testing.assert_array_equal(converted["ring"], [1, 2, 3])
        points["timestamp"] *= 1e-9
        with self.assertRaises(ValueError):
            point_lio.convert_cloud(point_cloud2.create_cloud(header, FIELDS, points))

    def test_turn_in_place(self):
        mount = Transform()
        mount.rotation.w = 1.0
        mount.translation.x = -0.1
        imu = Odometry()
        imu.pose.pose.position.y = 0.1
        imu.pose.pose.orientation.z = imu.pose.pose.orientation.w = math.sqrt(0.5)
        imu.twist.twist.angular.z = 1.0
        imu.twist.twist.linear.x = -0.1
        base = point_lio.planar_odom(imu, mount)
        self.assertAlmostEqual(base.pose.pose.position.y, 0)
        self.assertAlmostEqual(base.twist.twist.linear.x, 0)
        self.assertAlmostEqual(base.twist.twist.angular.z, 1)

    def test_corridor_distance(self):
        start = Odometry().pose.pose
        start.orientation.z = start.orientation.w = math.sqrt(0.5)
        start.position.y = 12.0
        end = Odometry().pose.pose
        end.position.x, end.position.y = 0.3, 17.0
        self.assertAlmostEqual(point_lio.forward_distance(start, end), 5.0)
        end.position.y = 9.0
        self.assertAlmostEqual(point_lio.forward_distance(start, end), -3.0)

    def test_navigation_odom_and_tf_match_and_reject_an_existing_transform(self):
        raw = Odometry(child_frame_id="livox_frame")
        raw.header.frame_id = "point_lio/odom"
        raw.header.stamp.sec = 12
        raw.pose.pose.orientation.w = 1.0
        raw.pose.pose.position.x = 1.25
        raw.pose.pose.position.z = 1.4
        node = Mock(odom_stamp=None, imu_from_base=Transform())
        node.imu_from_base.rotation.w = 1.0
        node.get_clock.return_value.now.return_value = SimpleNamespace(nanoseconds=12_000_000_000)
        node.tf.can_transform.return_value = True
        with self.assertRaisesRegex(RuntimeError, "already publishes"):
            point_lio.PointLio.on_odom(node, raw)
        node.broadcaster.sendTransform.assert_not_called()
        node.odom.publish.assert_not_called()
        node.tf.can_transform.return_value = False
        point_lio.PointLio.on_odom(node, raw)
        msg = node.odom.publish.call_args.args[0]
        tf = node.broadcaster.sendTransform.call_args.args[0]
        self.assertEqual((msg.header.frame_id, msg.child_frame_id), ("odom", "base_footprint"))
        self.assertEqual((tf.header, tf.child_frame_id), (msg.header, msg.child_frame_id))
        self.assertEqual((tf.transform.translation.x, tf.transform.translation.z), (1.25, 0.0))
        self.assertEqual(tf.transform.rotation, msg.pose.pose.orientation)

    def test_unsynchronized_scan_is_dropped_without_resetting_deadline(self):
        node = Mock(imu_stamp=1_000_000_000, cloud_stamp=None, broadcaster=None, deadline=42)
        scan = point_lio.PointCloud2()
        point_lio.PointLio.on_cloud(node, scan)
        node.cloud.publish.assert_not_called()
        self.assertEqual(node.deadline, 42)
        scan.header.stamp.sec = 1
        with patch.object(point_lio, "convert_cloud") as convert:
            point_lio.PointLio.on_cloud(node, scan)
            node.cloud.publish.assert_called_once_with(convert.return_value)

    def test_navigation_drops_backlog_and_resumes_with_fresh_scan(self):
        node = Mock(imu_stamp=2_000_000_000, cloud_stamp=1_000_000_000, deadline=42, odom_stamp=1)
        node.get_clock.return_value.now.return_value.nanoseconds = 3_000_000_000
        imu = Imu(header=Header(frame_id="livox_frame"))
        imu.header.stamp.sec = 1
        point_lio.PointLio.on_imu(node, imu)
        self.assertEqual(node.imu_stamp, 2_000_000_000)
        scan = point_lio.PointCloud2()
        with patch.object(point_lio, "convert_cloud") as convert:
            scan.header.stamp.sec = 2
            point_lio.PointLio.on_cloud(node, scan)
            convert.assert_not_called()
            imu.header.stamp.sec = scan.header.stamp.sec = 3
            point_lio.PointLio.on_imu(node, imu)
            point_lio.PointLio.on_cloud(node, scan)
            point_lio.PointLio.on_cloud(node, scan)
            node.cloud.publish.assert_called_once_with(convert.return_value)
        self.assertEqual(node.deadline, 42)

    def test_stale_estimate_does_not_publish_or_extend_deadline(self):
        raw = Odometry(child_frame_id="livox_frame")
        raw.header.frame_id = "point_lio/odom"
        raw.header.stamp.sec = 11
        raw.pose.pose.orientation.w = 1.0
        node = Mock(odom_stamp=10_000_000_000, imu_from_base=Transform(), deadline=42)
        node.imu_from_base.rotation.w = 1.0
        node.get_clock.return_value.now.return_value = SimpleNamespace(nanoseconds=12_000_000_000)
        point_lio.PointLio.on_odom(node, raw)
        node.broadcaster.sendTransform.assert_not_called()
        node.odom.publish.assert_not_called()
        self.assertEqual(node.deadline, 42)
        self.assertEqual(node.odom_stamp, 10_000_000_000)
        raw.header.stamp.sec = 11
        raw.header.stamp.nanosec = 900_000_000
        node.recovery = []
        node.deadline = time.monotonic() + 2
        point_lio.PointLio.on_odom(node, raw)
        node.broadcaster.sendTransform.assert_called_once()
        node.odom.publish.assert_called_once()

    def test_pause_requires_three_consistent_fresh_estimates(self):
        node = Mock(odom_stamp=None, imu_from_base=Transform(), recovery=[])
        node.imu_from_base.rotation.w = 1.0
        node.tf.can_transform.return_value = False
        node.check_recovery.side_effect = lambda base: point_lio.PointLio.check_recovery(node, base)

        def estimate(ms, x, yaw=0):
            raw = Odometry(child_frame_id="livox_frame")
            raw.header.frame_id = "point_lio/odom"
            raw.header.stamp = rclpy.time.Time(nanoseconds=ms * 1_000_000).to_msg()
            raw.pose.pose.position.x = x
            raw.pose.pose.orientation.z = math.sin(yaw / 2)
            raw.pose.pose.orientation.w = math.cos(yaw / 2)
            node.get_clock.return_value.now.return_value.nanoseconds = ms * 1_000_000
            point_lio.PointLio.on_odom(node, raw)

        estimate(1000, 1.0)
        node.deadline = time.monotonic() - 13
        estimate(16000, 1.0)
        estimate(16100, 0.0)
        estimate(16200, 1.0, math.pi)
        estimate(16300, 1.0)
        estimate(16400, 1.15)
        estimate(16500, 1.16)
        self.assertEqual(node.odom.publish.call_count, 1)
        self.assertEqual(node.broadcaster.sendTransform.call_count, 1)
        estimate(16600, 1.17)
        self.assertEqual(node.odom.publish.call_count, 2)
        self.assertEqual(node.broadcaster.sendTransform.call_count, 2)
        self.assertEqual(node.odom_stamp, 16_600_000_000)
        node.deadline = time.monotonic() - 31
        for ms in (50000, 50100, 50200):
            estimate(ms, 1.17)
        self.assertEqual(node.odom.publish.call_count, 2)

    @patch.dict(os.environ, ROS_DOMAIN_ID="176")
    def test_remote_estimator_keeps_extrinsics_and_remaps(self):
        mount = Transform()
        mount.rotation.w = 1.0
        local = point_lio.estimator_command(mount, "/livox/imu", None)
        command = point_lio.estimator_command(mount, "/livox/imu", "unitree@192.168.123.164")
        remote = shlex.split(command[-1])
        self.assertEqual(remote[2], Path(point_lio.__file__).with_name("point_lio_nx.sh").read_text())
        self.assertEqual(remote[4], "176")
        self.assertEqual(remote[7], "/ws/install/point_lio/share/point_lio/config/mid360.yaml")
        self.assertEqual(remote[8:], local[4:])

    @patch.dict(os.environ, G1_POINT_LIO_SSH="unitree@192.168.123.164")
    def test_remote_heartbeat_survives_blocked_spin_during_recovery(self):
        node = Mock(imu_stamp=1, odom_stamp=1, deadline=time.monotonic() - 13, imu_topic="/livox/imu")
        node.tf.lookup_transform.return_value.transform = Transform()
        node.tf.lookup_transform.return_value.transform.rotation.w = 1.0
        node.count_publishers.return_value = 0
        stop = point_lio.Event()
        with (patch.object(rclpy, "ok", return_value=True), patch.object(rclpy, "spin_once") as spin,
              patch.object(subprocess, "Popen") as launch):
            proc = launch.return_value
            proc.poll.return_value = None
            proc.stdin.write.side_effect = lambda data: stop.set()

            def block_until_heartbeat(*args, **kwargs):
                self.assertTrue(stop.wait(3))

            spin.side_effect = block_until_heartbeat
            point_lio.PointLio.run(node, stop)
            spin.assert_called_once()
            proc.stdin.write.assert_called_with(b"\n")
            proc.stdin.close.assert_called_once()
            proc.wait.assert_called_once()

    @patch.dict(os.environ, G1_POINT_LIO_SSH="")
    def test_estimate_timeout_stops_owned_process(self):
        node = Mock(imu_stamp=3_000_000_000, cloud_stamp=None, odom_stamp=1_000_000_000, deadline=0)
        node.get_clock.return_value.now.return_value = SimpleNamespace(nanoseconds=4_000_000_000)
        node.tf.lookup_transform.return_value.transform = Transform()
        node.tf.lookup_transform.return_value.transform.rotation.w = 1.0
        node.imu_topic = "/livox/imu"
        node.count_publishers.return_value = 0
        stop = Mock()
        stop.is_set.return_value = False
        with patch.object(rclpy, "ok", return_value=True), patch.object(subprocess, "Popen") as launch:
            proc = launch.return_value
            proc.poll.return_value = None
            with self.assertRaisesRegex(RuntimeError, "imu=1.000s, cloud=missing, odom=3.000s, spin gap=.*max spin gap=.*publishers:"):
                point_lio.PointLio.run(node, stop)
            proc.terminate.assert_called_once()
            proc.wait.assert_called_once()

    @unittest.skipUnless(os.environ.get("ROS_DOMAIN_ID") == "176" and
                         (os.environ.get("ROS_LOCALHOST_ONLY") == "1" or os.environ.get("G1_POINT_LIO_SSH")),
                         "requires test domain 176 and localhost or explicit SSH target")
    def test_estimator(self):
        rclpy.init()
        self.addCleanup(rclpy.try_shutdown)
        node = rclpy.create_node("g1_point_lio_test")
        self.addCleanup(node.destroy_node)
        imu = node.create_publisher(Imu, "/livox/imu", 50)
        cloud = node.create_publisher(point_lio.PointCloud2, "/scanner/cloud", 5)
        refs = [node.create_publisher(Odometry, topic, 5) for topic in ("/odom", "/rtabmap/odom")]
        outputs, logs = [], []
        node.create_subscription(Odometry, "/point_lio/odom", outputs.append, 10)
        node.create_subscription(Log, "/rosout", logs.append, 10)
        tf = StaticTransformBroadcaster(node)
        mounts = []
        for frame in ("livox_frame", "mid360_upright"):
            t = TransformStamped(child_frame_id=frame)
            t.header.frame_id = "base_footprint"
            t.transform.translation.z = 1.25
            t.transform.rotation.w = 1.0
            mounts.append(t)
        tf.sendTransform(mounts)

        # Sample the six faces of a room, with a real acquisition time for each return.
        rng = np.random.default_rng(42)
        points = np.zeros(4000, dtype=point_cloud2.dtype_from_fields(FIELDS))
        room = rng.uniform(-1, 1, (len(points), 3))
        room[np.arange(len(room)), rng.integers(0, 3, len(room))] = rng.choice([-1, 1], len(room))
        x, points["y"], points["z"] = (room * [4, 3, 1.25]).T
        dt = np.linspace(0, 0.1, len(points), endpoint=False)
        proc = subprocess.Popen([sys.executable, point_lio.__file__])
        try:
            start = time.monotonic()
            epoch = node.get_clock().now().nanoseconds
            for i in range(1800):
                if proc.poll() is not None:
                    self.fail(f"Point-LIO stopped with code {proc.returncode}")
                stamp = epoch + i * 5_000_000
                sample = Imu()
                sample.header.frame_id = "livox_frame"
                sample.header.stamp = rclpy.time.Time(nanoseconds=stamp).to_msg()
                sample.linear_acceleration.z = 1.0
                sample.linear_acceleration.x = sum(a for at, a in STEPS if i * 0.005 >= at) / 9.81
                imu.publish(sample)
                if i and i % 20 == 0:
                    t = i * 0.005 - 0.1 + dt
                    points["x"] = x - sum(0.5 * a * np.maximum(0, t - at) ** 2 for at, a in STEPS)
                    points["timestamp"] = stamp - 100_000_000 + dt * 1e9
                    header = Header(frame_id="mid360_upright")
                    header.stamp = rclpy.time.Time(nanoseconds=stamp - 100_000_000).to_msg()
                    cloud.publish(point_cloud2.create_cloud(header, FIELDS, points))
                    ref = Odometry(child_frame_id="base_footprint")
                    ref.header.stamp = sample.header.stamp
                    ref.pose.pose.orientation.w = 1.0
                    ref.pose.pose.position.x = float(x[-1] - points["x"][-1])
                    for pub in refs:
                        pub.publish(ref)
                rclpy.spin_once(node, timeout_sec=0)
                time.sleep(max(0, start + (i + 1) * 0.005 - time.monotonic()))
            self.assertGreater(len(outputs), 35)
            self.assertEqual(outputs[-1].child_frame_id, "base_footprint")
            self.assertEqual(outputs[-1].header.frame_id, "point_lio/odom")
            self.assertAlmostEqual(outputs[-1].pose.pose.position.x, 0.6, delta=0.08)
            reports = [log.msg for log in logs if log.msg.startswith("Forward (m)")]
            self.assertTrue(reports, "no synchronized comparison")
            np.testing.assert_allclose(
                [float(x) for x in re.findall(r"-?\d+\.\d+", reports[-1])], [0.6] * 3, atol=0.08
            )
            self.assertFalse(node.get_publishers_info_by_topic("/tf"))
        finally:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=6)
        self.assertEqual(proc.returncode, 0)
