#!/usr/bin/python3
"""Adapt Mid360 Point-LIO for G1 navigation or a standalone comparison."""

import math
import os
import shlex
from pathlib import Path
import subprocess
from threading import Event, Thread
import time

from geometry_msgs.msg import TransformStamped
from message_filters import ApproximateTimeSynchronizer, SimpleFilter, Subscriber
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu, PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformBroadcaster, TransformListener


INSTALL = Path(__file__).resolve().parents[1] / "rbnx-build/point_lio/install/point_lio"
EXECUTABLE = INSTALL / "lib/point_lio/pointlio_mapping"
ODOM_TOPIC = "/point_lio/odom"
RECOVERY_GRACE = 28.0  # After the two-second output deadline, expire at 30 s total.
FIELDS = [
    PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
    for i, name in enumerate(("x", "y", "z", "intensity", "time"))
] + [PointField(name="ring", offset=20, datatype=PointField.UINT16, count=1)]


def stamp_ns(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


def convert_cloud(msg):
    """The upstream XYZI/ring/time reader expects milliseconds from the scan header."""
    if msg.header.frame_id != "mid360_upright" or msg.height != 1 or not msg.width:
        raise ValueError("expected a raw mid360_upright scan on /scanner/cloud")
    points = point_cloud2.read_points(msg)
    if "timestamp" not in points.dtype.names or points.dtype["timestamp"] != np.float64:
        raise ValueError("expected Livox float64 timestamp in absolute nanoseconds")
    offsets = (points["timestamp"] - stamp_ns(msg)) * 1e-6
    if not (offsets.min() >= 0 and 50 <= offsets.max() <= 150):
        raise ValueError("invalid Livox scan time span relative to header")

    keep = (points["line"] < 4) & ((points["tag"] & 0x30) <= 0x10)
    for field in ("x", "y", "z", "intensity"):
        keep &= np.isfinite(points[field])
    if not keep.any():
        raise ValueError("no usable Mid360 returns")
    out = np.empty(keep.sum(), dtype=point_cloud2.dtype_from_fields(FIELDS))
    for field in ("x", "y", "z", "intensity"):
        out[field] = points[field][keep]
    out["ring"] = points["line"][keep]
    out["time"] = offsets[keep]
    return point_cloud2.create_cloud(msg.header, FIELDS, out)


def xyz(v):
    return np.array([v.x, v.y, v.z])


def rotation(q):
    return Rotation.from_quat([q.x, q.y, q.z, q.w])


def forward_distance(start, pose):
    """Project displacement onto each estimator's own initial heading."""
    delta = xyz(pose.position) - xyz(start.position)
    forward = rotation(start.orientation).apply([1, 0, 0])[:2]
    return np.dot(delta[:2], forward) / np.linalg.norm(forward)


def planar_odom(msg, imu_from_base):
    """Move the estimate from the IMU to the nominal sole plane before projecting."""
    pose, twist = msg.pose.pose, msg.twist.twist
    world_from_imu = rotation(pose.orientation)
    arm = xyz(imu_from_base.translation)
    position = xyz(pose.position) + world_from_imu.apply(arm)
    world_from_base = world_from_imu * rotation(imu_from_base.rotation)
    forward = world_from_base.apply([1, 0, 0])
    yaw = math.atan2(forward[1], forward[0])

    # The pinned estimator reports linear velocity in world axes and gyro in IMU axes.
    omega = xyz(twist.angular)
    velocity = xyz(twist.linear) + world_from_imu.apply(np.cross(omega, arm))
    body = Rotation.from_euler("z", -yaw).apply(velocity)
    derivative = np.cross(world_from_imu.apply(omega), forward)
    yaw_rate = np.cross(forward, derivative)[2] / np.dot(forward[:2], forward[:2])
    if not np.isfinite([*position, *body, yaw, yaw_rate]).all():
        raise ValueError("non-finite Point-LIO estimate")

    out = Odometry(header=Header(stamp=msg.header.stamp, frame_id=msg.header.frame_id),
                   child_frame_id="base_footprint")
    out.pose.pose.position.x, out.pose.pose.position.y = map(float, position[:2])
    out.pose.pose.orientation.z = math.sin(yaw / 2)
    out.pose.pose.orientation.w = math.cos(yaw / 2)
    out.twist.twist.linear.x, out.twist.twist.linear.y = map(float, body[:2])
    out.twist.twist.angular.z = float(yaw_rate)
    return out


def estimator_command(imu_from_lidar, imu_topic, host):
    install = Path("/ws/install/point_lio") if host else INSTALL
    args = [
        "--ros-args", "--params-file", str(install / "share/point_lio/config/mid360.yaml"),
        "-p", "common.lid_topic:=/point_lio/cloud",
        "-p", f"common.imu_topic:={imu_topic}",
        # Type 5 consumes measured offsets directly, without reconstructing scan timing.
        "-p", "preprocess.lidar_type:=5", "-p", "preprocess.timestamp_unit:=1",
        "-p", f"mapping.extrinsic_T:={xyz(imu_from_lidar.translation).tolist()}",
        "-p", f"mapping.extrinsic_R:={rotation(imu_from_lidar.rotation).as_matrix().ravel().tolist()}",
        "-p", "use_imu_as_input:=false", "-p", "odom_only:=true",
        "-p", "filter_size_surf:=0.2", "-p", "filter_size_map:=0.2",
        "-p", "cube_side_length:=400.0",
        "-p", "odom_header_frame_id:=point_lio/odom", "-p", "odom_child_frame_id:=livox_frame",
        "-r", "/odom_corrected:=/point_lio/imu_odom", "-r", "/tf:=/point_lio/tf",
    ]
    if not host:
        return [str(EXECUTABLE), *args]
    domain = str(int(os.environ.get("ROS_DOMAIN_ID", "0")))
    # Send the watchdog with its client so upgrades cannot leave an older timeout on the NX.
    launcher = Path(__file__).with_name("point_lio_nx.sh").read_text()
    remote = shlex.join(["bash", "-c", launcher, "point_lio_nx.sh", domain, *args])
    return ["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5",
            "-o", "ServerAliveInterval=2", "-o", "ServerAliveCountMax=2", "--", host, remote]


def heartbeat(pipe, done):
    try:
        while not done.wait(0.5):
            pipe.write(b"\n")
    except BrokenPipeError:
        # The main loop reports the SSH exit status.
        return


def pose_close(a, b, distance, angle):
    delta = math.hypot(a.position.x - b.position.x, a.position.y - b.position.y)
    yaw = (rotation(a.orientation).inv() * rotation(b.orientation)).magnitude()
    return delta <= distance and yaw <= angle


class PointLio(Node):
    """Only the deployed primitive owns the navigation transform."""

    def __init__(self, *, navigation=False, lidar_topic="/scanner/cloud", imu_topic="/livox/imu"):
        super().__init__("g1_point_lio")
        self.lidar_topic = lidar_topic
        self.imu_topic = imu_topic
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.broadcaster = TransformBroadcaster(self) if navigation else None
        self.cloud = self.create_publisher(PointCloud2, "/point_lio/cloud", 2)
        self.odom = self.create_publisher(Odometry, ODOM_TOPIC, 5)
        self.imu_stamp = None
        self.cloud_stamp = None
        self.odom_stamp = None
        self.last_pose = None
        self.recovery = []
        self.deadline = time.monotonic() + 20
        self.create_subscription(Imu, imu_topic, self.on_imu, qos_profile_sensor_data)
        if navigation:
            return
        self.origin = None
        self.next_report = 0
        self.lio = SimpleFilter()
        sources = [Subscriber(self, Odometry, topic, qos_profile=qos_profile_sensor_data)
                   for topic in ("/odom", "/rtabmap/odom")]
        sync = ApproximateTimeSynchronizer([*sources, self.lio], queue_size=50, slop=0.05)
        sync.registerCallback(self.compare)

    def compare(self, sdk, icp, lio):
        if stamp_ns(lio) < self.next_report:
            return
        poses = [msg.pose.pose for msg in (sdk, icp, lio)]
        if icp.pose.covariance[0] >= 9999 or any(
            not np.isfinite(xyz(p.position)).all()
            or not 0.99 < np.linalg.norm([*xyz(p.orientation), p.orientation.w]) < 1.01
            for p in poses
        ):
            self.get_logger().warning("Invalid odometry, skipping comparison", throttle_duration_sec=2.0)
            return
        if self.origin is None:
            self.origin = poses
        distances = [forward_distance(a, b) for a, b in zip(self.origin, poses)]
        self.get_logger().info("Forward (m)   SDK %.3f   ICP %.3f   Point-LIO %.3f" % tuple(distances))
        self.next_report = stamp_ns(lio) + 1_000_000_000

    def on_imu(self, msg):
        if msg.header.frame_id != "livox_frame":
            raise ValueError("expected livox_frame on /livox/imu")
        if self.odom_stamp is None:
            if not 0.9 < np.linalg.norm(xyz(msg.linear_acceleration)) < 1.1:
                raise ValueError("expected a stationary Mid360 IMU with acceleration in g")
            if np.linalg.norm(xyz(msg.angular_velocity)) > 0.1:
                raise ValueError("keep G1 stationary while initializing Point-LIO")
        stamp = stamp_ns(msg)
        if self.imu_stamp is not None and stamp <= self.imu_stamp:
            self.get_logger().warning("Non-increasing IMU timestamp", throttle_duration_sec=2.0)
            return
        self.imu_stamp = stamp

    def on_cloud(self, msg):
        stamp = stamp_ns(msg)
        if self.cloud_stamp is not None and stamp <= self.cloud_stamp:
            self.get_logger().warning("Dropping duplicate or out-of-order scan", throttle_duration_sec=2.0)
            return
        if self.broadcaster and abs(self.get_clock().now().nanoseconds - stamp) > 500_000_000:
            self.get_logger().warning("Dropping scan: over 0.5 s from ROS time", throttle_duration_sec=2.0)
            return
        if abs(self.imu_stamp - stamp) > 500_000_000:
            self.get_logger().warning(
                "Dropping scan: Mid360 lidar and IMU timestamps differ by over 0.5 s",
                throttle_duration_sec=2.0,
            )
            return
        try:
            converted = convert_cloud(msg)
        except ValueError as exc:
            self.get_logger().warning(f"Dropping scan: {exc}", throttle_duration_sec=2.0)
            return
        self.cloud.publish(converted)
        self.cloud_stamp = stamp

    def check_recovery(self, base):
        stamp = stamp_ns(base)
        pose = base.pose.pose
        if not pose_close(self.last_pose, pose, 0.20, 0.25):
            self.recovery.clear()
            self.get_logger().warning("Point-LIO pose discontinuity, withholding TF", throttle_duration_sec=2.0)
            return False
        if self.recovery:
            previous = self.recovery[-1]
            if not (0 < stamp - stamp_ns(previous) <= 250_000_000 and
                    pose_close(previous.pose.pose, pose, 0.08, 0.12)):
                self.recovery.clear()
        self.recovery.append(base)
        if len(self.recovery) < 3:
            return False
        self.recovery.clear()
        self.get_logger().info("Point-LIO pose continuity verified, resuming odometry")
        return True

    def on_odom(self, msg):
        stamp = stamp_ns(msg)
        if msg.header.frame_id != "point_lio/odom" or msg.child_frame_id != "livox_frame":
            raise ValueError("unexpected Point-LIO estimate frames")
        if self.odom_stamp is not None and stamp <= self.odom_stamp:
            self.get_logger().warning("Skipping non-increasing Point-LIO timestamp", throttle_duration_sec=2.0)
            return
        # Only fresh estimates may publish TF or refresh the output deadline.
        if self.broadcaster and abs(self.get_clock().now().nanoseconds - stamp) > 500_000_000:
            self.get_logger().warning(
                "Dropping Point-LIO estimate: timestamp differs from ROS time by over 0.5 s",
                throttle_duration_sec=2.0,
            )
            return
        base = planar_odom(msg, self.imu_from_base)
        if self.broadcaster:
            if self.odom_stamp is None and self.tf.can_transform("odom", "base_footprint", rclpy.time.Time()):
                raise RuntimeError("another node already publishes odom to base_footprint")
            if self.odom_stamp is not None and (
                self.recovery or stamp - self.odom_stamp >= 2_000_000_000 or time.monotonic() >= self.deadline
            ):
                if time.monotonic() >= self.deadline + RECOVERY_GRACE or not self.check_recovery(base):
                    return
            self.last_pose = base.pose.pose
            base.header.frame_id = "odom"
            tf = TransformStamped(header=base.header, child_frame_id=base.child_frame_id)
            tf.transform.translation.x = base.pose.pose.position.x
            tf.transform.translation.y = base.pose.pose.position.y
            tf.transform.rotation = base.pose.pose.orientation
            self.broadcaster.sendTransform(tf)
        self.odom.publish(base)
        if self.odom_stamp is None:
            self.get_logger().info(f"Publishing {ODOM_TOPIC} in {base.header.frame_id}")
        if not self.broadcaster:
            self.lio.signalMessage(base)
            if stamp > self.next_report + 1_000_000_000:
                self.get_logger().warning("No synchronized /odom and /rtabmap/odom", throttle_duration_sec=5.0)
        self.odom_stamp = stamp
        self.deadline = time.monotonic() + 2

    def run(self, stop, ready=None):
        self.get_logger().info("Keep G1 stationary until Point-LIO publishes odometry")
        frames = ("base_footprint", "mid360_upright")
        latest = rclpy.time.Time()
        while self.imu_stamp is None or not all(
            self.tf.can_transform("livox_frame", frame, latest) for frame in frames
        ):
            if stop.is_set() or not rclpy.ok():
                return
            if time.monotonic() > self.deadline:
                raise RuntimeError("missing /livox/imu or G1 Mid360 mount TF")
            rclpy.spin_once(self, timeout_sec=0.1)
        self.imu_from_base, imu_from_lidar = [
            self.tf.lookup_transform("livox_frame", frame, latest).transform for frame in frames
        ]
        if self.count_publishers(ODOM_TOPIC) > 1 or self.count_publishers("/point_lio/imu_odom"):
            raise RuntimeError("Point-LIO is already running. Stop the other instance first.")
        self.create_subscription(PointCloud2, self.lidar_topic, self.on_cloud, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/point_lio/imu_odom", self.on_odom, 5)
        host = os.environ.get("G1_POINT_LIO_SSH")
        command = estimator_command(imu_from_lidar, self.imu_topic, host)
        if host:
            self.get_logger().info(f"Starting Point-LIO on {host}")
        proc = subprocess.Popen(command, stdin=subprocess.PIPE if host else None, bufsize=0)
        done = Event()
        try:
            if host:
                sender = Thread(target=heartbeat, args=(proc.stdin, done), daemon=True)
                sender.start()
            last_spin = time.monotonic()
            max_gap = 0.0
            while rclpy.ok() and not stop.is_set():
                if proc.poll() is not None:
                    raise RuntimeError(f"Point-LIO exited with code {proc.returncode}")
                now = time.monotonic()
                max_gap = max(max_gap, now - last_spin)
                if (self.broadcaster and self.odom_stamp is not None and
                        self.deadline < now < self.deadline + RECOVERY_GRACE):
                    self.get_logger().warning("Waiting for continuous Point-LIO output", throttle_duration_sec=5.0)
                elif now > self.deadline:
                    ros_now = self.get_clock().now().nanoseconds
                    ages = ", ".join(
                        f"{name}=missing" if stamp is None else f"{name}={(ros_now - stamp) * 1e-9:.3f}s"
                        for name, stamp in (("imu", self.imu_stamp), ("cloud", self.cloud_stamp),
                                            ("odom", self.odom_stamp))
                    )
                    raise RuntimeError(
                        f"no fresh Point-LIO output: {ages}, spin gap={now - last_spin:.3f}s"
                        f", max spin gap={max_gap:.3f}s since last estimate"
                        f", publishers: imu={self.count_publishers(self.imu_topic)}"
                        f", cloud={self.count_publishers(self.lidar_topic)}"
                    )
                last_spin = now
                previous = self.odom_stamp
                rclpy.spin_once(self, timeout_sec=0.1)
                if self.odom_stamp != previous:
                    max_gap = 0.0
                if ready is not None and self.odom_stamp is not None and not ready.done():
                    ready.set_result(None)
        finally:
            if host:
                done.set()
                if sender.is_alive():
                    sender.join(timeout=0.5)
                proc.stdin.close()
            else:
                proc.terminate()
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()


if __name__ == "__main__":
    rclpy.init()
    node = PointLio()
    try:
        node.run(Event())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
