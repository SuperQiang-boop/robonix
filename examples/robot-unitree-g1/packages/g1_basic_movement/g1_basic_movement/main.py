#!/usr/bin/env python3
"""g1_basic_movement — Velocity-based basic movement skill for Unitree G1.

Exposes two MCP tools:
  - move: drive with linear/angular velocity for a specified duration
  - stop: immediately zero all velocities

Publishes geometry_msgs/Twist on the configured twist topic
at 10 Hz to satisfy the chassis 300 ms watchdog.
"""
from __future__ import annotations

import logging
import math
import os
import threading
import time

from g1_basic_movement_mcp import (
    Move_Request,
    Move_Response,
    Stop_Request,
    Stop_Response,
)
from robonix_api import Err, Ok, Skill

logging.basicConfig(
    level=os.environ.get("G1_BASIC_MOVEMENT_LOG_LEVEL", "INFO").upper(),
    format="[g1_basic_movement] %(levelname)s %(message)s",
)
log = logging.getLogger("g1_basic_movement")

skill = Skill(id="g1_basic_movement", namespace="robonix/skill/g1_basic_movement")

# ── Limits (match g1_chassis daemon clamps) ──────────────────────
_MAX_VX = 0.25   # m/s
_MAX_VY = 0.15   # m/s
_MAX_WZ = 0.30   # rad/s
_MAX_DURATION = 1.0  # seconds
_MIN_DURATION = 0.1
_PUBLISH_HZ = 10.0

# ── ROS2 state (initialized in on_activate) ──────────────────────
_node = None
_pub = None
_ros_thread = None
_stop_event = threading.Event()
_move_lock = threading.Lock()
_moving = False


_scan = None
_topic = None


def _receive_scan(msg):
    global _scan
    _scan = msg


def _clear():
    scan = _scan
    if scan is None or scan.header.frame_id != "livox_frame":
        return False
    stamp = scan.header.stamp
    age = time.time() - stamp.sec - stamp.nanosec * 1e-9
    return (-.05 <= age <= .38 and len(scan.ranges) == 384
            and all(math.isfinite(r) and r > .5 for r in scan.ranges))


def _publish(vx: float, vy: float, wz: float) -> None:
    from geometry_msgs.msg import Twist

    if _pub is not None:
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = vx, vy, wz
        _pub.publish(msg)


def _publish_zero() -> None:
    _publish(0.0, 0.0, 0.0)


def _ros_spin() -> None:
    """Background thread: spin the ROS2 node."""
    import rclpy

    try:
        rclpy.spin(_node)
    except Exception:
        pass


# ── MCP tools ────────────────────────────────────────────────────

@skill.mcp("robonix/skill/g1_basic_movement/move")
def move(req: Move_Request) -> Move_Response:
    """Move the robot with specified velocity for a given duration."""
    global _moving

    vx, vy, wz, duration_s = map(float, (req.vx, req.vy, req.wz, req.duration_s))
    if not (math.hypot(vx, vy) <= _MAX_VX and abs(vy) <= _MAX_VY
            and abs(wz) <= _MAX_WZ and _MIN_DURATION <= duration_s <= _MAX_DURATION):
        return Move_Response(accepted=False, detail="outside low-speed or 0.1-1 second limits")

    if _node is None:
        return Move_Response(accepted=False, detail="ROS2 node not initialized")

    if not _clear() or _pub is None or _pub.get_subscription_count() != 1:
        return Move_Response(accepted=False, detail="check scan clearance or chassis connection")

    with _move_lock:
        if _moving:
            return Move_Response(
                accepted=False,
                detail="a movement is already in progress; call stop first",
            )
        _moving = True
        _stop_event.clear()

    log.info("move vx=%.3f vy=%.3f wz=%.3f duration=%.2fs", vx, vy, wz, duration_s)

    try:
        deadline = time.monotonic() + duration_s
        period = 1.0 / _PUBLISH_HZ
        while time.monotonic() < deadline:
            with _move_lock:
                if (_stop_event.is_set() or not _clear() or _pub is None
                        or _pub.get_subscription_count() != 1):
                    return Move_Response(accepted=False, detail="interrupted or input unavailable")
                _publish(vx, vy, wz)
            time.sleep(period)
    finally:
        _publish_zero()
        with _move_lock:
            _moving = False

    return Move_Response(accepted=True, detail="velocity interval ended; displacement not verified")


@skill.mcp("robonix/skill/g1_basic_movement/stop")
def stop(req: Stop_Request) -> Stop_Response:
    """Emergency stop — immediately zero all velocities."""
    with _move_lock:
        _stop_event.set()
        _publish_zero()
    log.info("stop: velocities zeroed")
    return Stop_Response(accepted=True, detail="velocities zeroed")


# ── Lifecycle ────────────────────────────────────────────────────

@skill.on_init
def initialize(config: dict):
    global _topic
    _topic = config.get("twist_in_topic")
    if not _topic or _topic in ("/cmd_vel", "/teb_check/cmd_vel"):
        return Err("dedicated chassis input required")
    return Ok()


@skill.on_activate
def activate():
    """Start the ROS2 node and publisher."""
    global _node, _pub, _ros_thread

    import rclpy
    from rclpy.node import Node

    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import LaserScan
    from rclpy.qos import qos_profile_sensor_data

    if not rclpy.ok():
        rclpy.init(args=[])

    _node = Node("g1_basic_movement_skill")
    _node.create_subscription(LaserScan, "/cad_scan_fusion", _receive_scan, qos_profile_sensor_data)
    _pub = _node.create_publisher(Twist, _topic, 1)

    _ros_thread = threading.Thread(target=_ros_spin, daemon=True)
    _ros_thread.start()

    log.info("ROS2 node started, publishing Twist on %s", _topic)
    return Ok()


@skill.on_deactivate
def deactivate():
    """Stop movement and shut down the ROS2 node."""
    global _node, _pub, _ros_thread

    with _move_lock:
        _stop_event.set()
        _publish_zero()

    if _node is not None:
        _node.destroy_node()
        _node = None
        _pub = None

    import rclpy
    if rclpy.ok():
        rclpy.shutdown()

    if _ros_thread is not None:
        _ros_thread.join(timeout=2.0)
        _ros_thread = None

    log.info("ROS2 node stopped")
    return Ok()


if __name__ == "__main__":
    skill.run()
