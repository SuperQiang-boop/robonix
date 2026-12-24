import csv
import math
from pathlib import Path
import sqlite3
import sys
from tempfile import TemporaryDirectory
import unittest

from nav_msgs.msg import Odometry
from rclpy.serialization import serialize_message

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import corridor


def odom(tick, x, y=0.0, yaw=0.0):
    msg = Odometry()
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(tick * 100_000_000, corridor.SECOND)
    msg.pose.pose.position.x = float(x)
    msg.pose.pose.position.y = float(y)
    msg.pose.pose.orientation.z = math.sin(yaw / 2)
    msg.pose.pose.orientation.w = math.cos(yaw / 2)
    return msg


class TestCorridor(unittest.TestCase):
    def test_one_pass_with_a_gap_and_two_frozen_lidar_estimates(self):
        detector = corridor.AutoMarks()
        for i in range(41):
            detector.observe(*[odom(i, 0)] * 3)
        self.assertEqual(detector.mark, 4 * corridor.SECOND)
        for i in range(41, 101):
            detector.observe(odom(i, i / 10), odom(i, 1), odom(i, 1))
        self.assertTrue(detector.moving)
        self.assertFalse(detector.done)
        for i in range(101, 125):
            detector.observe(*[odom(i, 10)] * 3)
        for i in range(125, 140):
            bad = odom(i, 10)
            bad.pose.covariance[0] = 9999.0
            detector.observe(odom(i, 10), bad, odom(i, 10))
        for i in range(140, 180):
            detector.observe(*[odom(i, 10)] * 3)
        self.assertFalse(detector.done)
        detector.observe(*[odom(180, 10)] * 3)
        self.assertTrue(detector.done)
        self.assertEqual(detector.mark, 18 * corridor.SECOND)

    def test_unmeasured_pass_compares_each_start_heading(self):
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            (folder / "bag").mkdir()
            (folder / "marks.csv").write_text("actual_m,time_ns\n,2000000000\n,4000000000\n,6000000000\n")
            db = sqlite3.connect(folder / "bag/run.db3")
            db.executescript("CREATE TABLE topics(id, name); CREATE TABLE messages(id, topic_id, timestamp, data);")
            for j, topic in enumerate(corridor.SOURCES):
                db.execute("INSERT INTO topics VALUES (?, ?)", (j, topic))
                for i in range(10, 61):
                    if j == 1 and i > 42:
                        continue
                    offset = j * 0.02
                    travel = 10 - j + (i / 10 + offset - 3.5) if i > 25 else 0
                    msg = odom(i, 3 + j, -2 + travel, math.pi / 2)
                    msg.header.stamp.nanosec += j * 20_000_000
                    db.execute("INSERT INTO messages VALUES (?, ?, ?, ?)",
                               (i, j, corridor.stamp_ns(msg), serialize_message(msg)))
            db.commit()
            db.close()
            corridor.report(folder)
            with (folder / "comparison.csv").open() as output:
                rows = list(csv.DictReader(output))
            self.assertEqual([float(r["forward_m"]) for r in rows[3:6]], [10, 9, 8])
            self.assertEqual(float(rows[3]["spread_m"]), 2)
            self.assertEqual(float(rows[4]["net_xy_m"]), 9)
            self.assertEqual(rows[6]["spread_m"], "")
            self.assertEqual(rows[7]["forward_m"], "")
            self.assertNotIn("abs_pct", rows[0])
