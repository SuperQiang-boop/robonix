#!/usr/bin/python3
"""Record one supervised G1 corridor pass without sending motion commands."""

import argparse
from collections import deque
from contextlib import closing
import csv
import math
from pathlib import Path
import select
import shutil
import signal
import sqlite3
from statistics import median
import subprocess
import sys
import time

from message_filters import ApproximateTimeSynchronizer, Subscriber
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message

from point_lio import stamp_ns


SOURCES = {"/odom": "SDK", "/rtabmap/odom": "ICP", "/point_lio/odom": "Point-LIO"}
TOPICS = [*SOURCES, "/scanner/cloud", "/livox/imu", "/tf", "/tf_static", "/odom_info"]
SECOND = 1_000_000_000


def planar_pose(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    if not (msg.pose.covariance[0] < 9999 and math.isfinite(p.x) and math.isfinite(p.y)
            and 0.99 < math.hypot(q.x, q.y, q.z, q.w) < 1.01):
        return None
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
    return p.x, p.y, yaw


def stationary(poses):
    x, y, yaw = poses[0]
    return all(math.hypot(px - x, py - y) < 0.08
               and abs(math.remainder(a - yaw, math.tau)) < 0.12 for px, py, a in poses)


class AutoMarks:
    """Use synchronized poses to detect the two stationary ends of one pass."""

    def __init__(self):
        self.window = deque(maxlen=500)
        self.origin = None
        self.moving = False
        self.done = False
        self.mark = None
        self.deadline = time.monotonic() + 30

    def stopped(self):
        if self.window[-1][0] - self.window[0][0] < 4 * SECOND:
            return False
        # Both lidar estimates can freeze together in a featureless corridor.
        sdk, icp, lio = map(stationary, zip(*(p for _, p in self.window)))
        return sdk and (icp or lio)

    def observe(self, *msgs):
        stamp = min(map(stamp_ns, msgs))
        poses = tuple(map(planar_pose, msgs))
        if None in poses or (self.window and stamp <= self.window[-1][0]):
            return
        self.deadline = time.monotonic() + 5
        if self.window and stamp - self.window[-1][0] > SECOND // 2:
            self.window.clear()
        self.window.append((stamp, poses))
        while len(self.window) > 1 and stamp - self.window[1][0] >= 4 * SECOND:
            self.window.popleft()

        if self.origin is None:
            if not self.stopped():
                return
            self.origin = poses
            print("Ready. Start the supervised pass.", flush=True)
        elif not self.moving:
            self.moving = sum(math.dist(a[:2], b[:2]) > 0.20
                              for a, b in zip(self.origin, poses)) >= 2
            if self.moving:
                print("Motion detected. Stand still for 4 s at the end.", flush=True)
        elif self.stopped():
            self.done = True
            print("Stationary again. Finishing recording.", flush=True)
        if self.mark is None or self.done or stamp - self.mark >= SECOND:
            self.mark = stamp


def automatic_marks():
    rclpy.init(args=[])
    node = rclpy.create_node("g1_corridor")
    try:
        detector = AutoMarks()
        subs = [Subscriber(node, Odometry, topic, qos_profile=qos_profile_sensor_data)
                for topic in SOURCES]
        sync = ApproximateTimeSynchronizer(subs, queue_size=50, slop=0.05)
        sync.registerCallback(detector.observe)
        print("Keep G1 still. Waiting for SDK, ICP and Point-LIO.", flush=True)
        while rclpy.ok() and not detector.done:
            previous = detector.mark
            rclpy.spin_once(node, timeout_sec=0.2)
            if time.monotonic() > detector.deadline:
                raise RuntimeError("No fresh synchronized odometry. Check all three sources.")
            yield ("", detector.mark) if previous != detector.mark else None
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def manual_marks():
    started, last = time.monotonic(), -1.0
    print("Wait 5 s. Enter 0, then each measured distance in metres. Enter q to finish.", flush=True)
    while True:
        yield None
        if not select.select([sys.stdin], [], [], 0.5)[0]:
            continue
        line = sys.stdin.readline()
        if not line or line.strip().lower() == "q":
            return
        try:
            actual = float(line)
        except ValueError:
            actual = math.nan
        if not math.isfinite(actual) or actual <= last or (last < 0 and actual != 0):
            print("Enter 0 first, then increasing distances in metres.", flush=True)
            continue
        if time.monotonic() - started < 5:
            print("Wait for 5 seconds of recording and enter 0 again.", flush=True)
            continue
        yield actual, time.time_ns()
        last = actual
        print(f"Marked {actual:g} m", flush=True)


def measure(db, topic, stamp, auto):
    # Manual marks use the keyboard clock. Allow 0.4 s for ICP processing.
    end = stamp if auto else stamp - 400_000_000
    rows = db.execute(
        "SELECT data FROM messages WHERE topic_id IN (SELECT id FROM topics WHERE name=?) "
        "AND timestamp BETWEEN ? AND ?", (topic, end - 1_500_000_000, end + SECOND))
    samples = []
    for (data,) in rows:
        msg = deserialize_message(data, Odometry)
        t = stamp_ns(msg)
        if end - SECOND <= t <= end and (pose := planar_pose(msg)):
            samples.append((t - end, *pose))
    if len(samples) < 4:
        return None
    stamps, x, y, yaw = zip(*sorted(samples))
    if stamps[-1] - stamps[0] < 600_000_000:
        return None
    if auto:
        # Different sampling rates bias a moving robot's median unless the times match.
        if stamps[0] > -700_000_000 or stamps[-1] < -300_000_000 or max(np.diff(stamps)) > SECOND // 2:
            return None
        grid = np.arange(-7, -2) * 100_000_000
        x, y, yaw = (np.interp(grid, stamps, v) for v in (x, y, np.unwrap(yaw)))
    angle = math.atan2(sum(map(math.sin, yaw)), sum(map(math.cos, yaw)))
    return median(x), median(y), angle, len(samples)


def displacement(start, pose):
    if pose is None:
        return None
    x0, y0, a, _ = start
    x, y, yaw, n = pose
    dx, dy = x - x0, y - y0
    forward = dx * math.cos(a) + dy * math.sin(a)
    lateral = dy * math.cos(a) - dx * math.sin(a)
    return forward, lateral, math.degrees(math.remainder(yaw - a, math.tau)), n


def report(folder):
    bag, = (folder / "bag").glob("*.db3")
    with (folder / "marks.csv").open() as marks:
        rows = list(csv.DictReader(marks))
    if not rows:
        raise RuntimeError("No start recorded. Check odometry and keep G1 still until ready.")
    auto = rows[0]["actual_m"] == ""
    epoch = int(rows[0]["time_ns"])
    result = folder / ("comparison.csv" if auto else "errors.csv")
    with closing(sqlite3.connect(bag.resolve().as_uri() + "?mode=ro", uri=True)) as db:
        counts = dict(db.execute("SELECT name, count(messages.id) FROM topics LEFT JOIN messages "
                                 "ON topics.id=messages.topic_id GROUP BY name"))
        print("Messages:", "  ".join(f"{k}={counts.get(k, 0)}" for k in TOPICS))
        start = [measure(db, topic, epoch, auto) for topic in SOURCES]
        if None in start:
            raise RuntimeError("Missing start samples in the bag. Check all three topics.")
        with result.open("w") as out:
            writer = csv.writer(out)
            header = (["elapsed_s", "source", "forward_m", "spread_m", "net_xy_m"] if auto else
                      ["actual_m", "source", "forward_m", "error_m", "abs_pct"])
            writer.writerow(header + ["lateral_m", "yaw_change_deg", "samples", "mark_time_ns"])
            for mark in rows:
                stamp = int(mark["time_ns"])
                poses = start if stamp == epoch else [measure(db, t, stamp, auto) for t in SOURCES]
                values = list(map(displacement, start, poses))
                at = round((stamp - epoch) / SECOND, 3) if auto else float(mark["actual_m"])
                write_mark(writer, at, stamp, values, auto, mark is rows[-1])
    print("Results:", result)


def write_mark(writer, at, stamp, values, auto, last):
    distances = [v[0] for v in values if v]
    spread = round(max(distances) - min(distances), 4) if None not in values else ""
    for label, value in zip(SOURCES.values(), values):
        if value is None:
            print(f"Missing {label} samples at {at:g}")
            writer.writerow([at, label, "", "", "", "", "", 0, stamp])
            continue
        forward, lateral, angle, n = value
        if auto:
            net = round(math.hypot(forward, lateral), 4)
            metrics = [spread, net]
            if last:
                print(f"{label:9} forward {forward:.3f} m  net_xy_m {net}  spread_m {spread}")
        else:
            error = forward - at
            metrics = [round(error, 4), f"{100 * abs(error) / at:.2f}" if at else ""]
            print(f"{at:g} m  {label:9} forward {forward:.3f} m  error {error:+.3f} m")
        writer.writerow([at, label, round(forward, 4), *metrics,
                         round(lateral, 4), round(angle, 3), n, stamp])


def record(manual):
    folder = Path.cwd() / "data" / time.strftime("corridor-%Y%m%d-%H%M%S")
    folder.mkdir(parents=True)
    print("Saving to", folder, flush=True)
    proc = subprocess.Popen(["/opt/ros/humble/bin/ros2", "bag", "record", "-s", "sqlite3",
                             "-o", str(folder / "bag"), *TOPICS],
                            stdin=subprocess.DEVNULL, start_new_session=True)
    try:
        marks = manual_marks() if manual else automatic_marks()
        with closing(marks), (folder / "marks.csv").open("w") as out:
            writer = csv.writer(out)
            writer.writerow(["actual_m", "time_ns"])
            started = time.monotonic()
            for mark in marks:
                if proc.poll() is not None:
                    raise RuntimeError(f"ros2 bag stopped unexpectedly ({proc.returncode})")
                if shutil.disk_usage(folder).free < 2 * 1024**3 or time.monotonic() - started > 900:
                    print("Partial recording. Reached the 2 GiB free space or 15 minute limit.")
                    break
                if mark:
                    writer.writerow(mark)
                    out.flush()
    except (KeyboardInterrupt, ExternalShutdownException):
        print("Recording interrupted.")
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                proc.terminate()
                proc.wait(timeout=5)
                raise
    if not (folder / "bag/metadata.yaml").exists():
        raise RuntimeError("Recording was not finalized. Check the ros2 bag log.")
    return folder


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", nargs="?", type=Path, help="reanalyse a recorded corridor directory")
    parser.add_argument("--manual", action="store_true", help="enter measured distances in metres")
    args = parser.parse_args()
    report(args.folder or record(args.manual))
