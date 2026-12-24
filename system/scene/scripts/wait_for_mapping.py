#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""Wait for a usable occupancy grid and continuous navigation TF before loading Scene."""

import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import Buffer, TransformException, TransformListener


def wait_for_mapping(node, timeout=30.0, stable=5.0):
    tf = Buffer()
    _listener = TransformListener(tf, node)
    have_map = False

    def on_grid(grid):
        nonlocal have_map
        cells = grid.info.width * grid.info.height
        have_map = (grid.header.frame_id == "map" and grid.info.resolution > 0
                    and cells > 0 and len(grid.data) == cells and grid.data.count(-1) < cells)

    # RTAB-Map can retain the same grid while the robot stands still.
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OccupancyGrid, "/map", on_grid, qos)
    last_check = time.monotonic()
    deadline = last_check + timeout
    since = None
    reason = "waiting for /map"
    node.get_logger().info("Waiting for /map and stable map -> odom -> base_footprint TF")
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        now = time.monotonic()
        if now - last_check < 0.05:
            continue
        if now - last_check > 0.5:
            since = None
        last_check = now
        if not have_map:
            reason = "no valid /map grid"
            since = None
            continue
        try:
            for parent, child in (("odom", "base_footprint"), ("map", "odom")):
                transform = tf.lookup_transform(parent, child, rclpy.time.Time())
                stamp = rclpy.time.Time.from_msg(transform.header.stamp)
                if abs((node.get_clock().now() - stamp).nanoseconds) > 500_000_000:
                    reason = f"stale TF {parent} -> {child}"
                    since = None
                    break
            else:
                if since is None:
                    since = now
                if now - since >= stable:
                    node.get_logger().info("Mapping ready, starting Scene")
                    return
                reason = f"TF stable for only {now - since:.1f}s"
        except TransformException as error:
            reason = str(error)
            since = None
    raise SystemExit(f"Scene startup stopped after {timeout:g}s: {reason}")


if __name__ == "__main__":
    rclpy.init()
    node = rclpy.create_node("scene_wait_for_mapping")
    try:
        wait_for_mapping(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
