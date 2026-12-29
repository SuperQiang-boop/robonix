#!/usr/bin/env python3
"""Probe ROS/SDK teardown on the G1 without sending any motion command.

The trial controller segfaulted after printing ``closed`` in two runs
(phase-trial.log and trial020.log). This probe recreates the same import,
initialisation and shutdown order in three pieces so the crash can be
attributed: ``ros``, ``sdk``, or ``both``. Run it repeatedly from the shell
and inspect exit codes; save stderr when a run reports Segmentation fault.

Run inside the nav image with the ROS environment sourced, for example:

    source /opt/ros/humble/setup.bash
    python3 -u exit_probe.py --mode both --seconds 1

``--read-state`` only calls GetFsmId (read-only); every other SDK path never
sends a command.
"""

import argparse
import time

# Keep the SDK client alive until interpreter exit, as pivot-control.py did,
# so the probe exercises the same teardown path.
ROBOT = None


def build_ros():
    import rclpy
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import Path, Odometry
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Bool, Float32, String
    from std_srvs.srv import Trigger

    rclpy.init()
    node = rclpy.create_node("exit_probe")
    node.create_publisher(String, "/lab_trial/status", 1)
    node.create_client(Trigger, "/teb_polar_node/cancel_planning")
    for cls, topic in [
        (Bool, "/lab_trial/cmd_vel_pause"),
        (PoseStamped, "/goal_pose"),
        (Path, "/global_planner/path"),
        (Twist, "/lab_preview/cmd_vel"),
        (LaserScan, "/cad_scan_fusion"),
        (Odometry, "/baselink2map"),
        (Float32, "/localization_3d_confidence"),
    ]:
        node.create_subscription(cls, topic, lambda msg: None, 1)
    return rclpy, node


def build_sdk(interface, read_state):
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient

    ChannelFactoryInitialize(0, interface)
    robot = LocoClient()
    robot.SetTimeout(0.5)
    robot.Init()
    if read_state:
        print("fsm", robot.GetFsmId(), flush=True)
    return robot


def shutdown_sdk(robot):
    """Best-effort channel close before interpreter exit; the SDK has no public shutdown."""
    import gc

    from unitree_sdk2py.core.channel import ChannelFactory

    stub = getattr(robot, "_ClientBase__stub", None)
    if stub is not None:
        recv = getattr(stub, "_ClientStub__recvChannel", None)
        send = getattr(stub, "_ClientStub__sendChannel", None)
        if recv is not None:
            recv.CloseReader()
        if send is not None:
            send.CloseWriter()
    factory = ChannelFactory()
    cls = type(factory)
    cls._ChannelFactory__participant = None
    cls._ChannelFactory__domain = None
    cls._ChannelFactory__initialized = False
    gc.collect()


def main():
    global ROBOT
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("ros", "sdk", "both"), default="both")
    parser.add_argument("--interface", default="enP4p65s0")
    parser.add_argument("--seconds", type=float, default=1.0)
    parser.add_argument("--read-state", action="store_true")
    parser.add_argument("--cleanup", choices=("none", "close", "os-exit"), default="none")
    args = parser.parse_args()

    rclpy = node = None
    if args.mode in ("ros", "both"):
        rclpy, node = build_ros()
    if args.mode in ("sdk", "both"):
        ROBOT = build_sdk(args.interface, args.read_state)

    deadline = time.monotonic() + args.seconds
    while time.monotonic() < deadline:
        if node is not None:
            rclpy.spin_once(node, timeout_sec=0.05)
        else:
            time.sleep(0.05)

    if node is not None:
        node.destroy_node()
    if rclpy is not None:
        rclpy.try_shutdown()
    if args.cleanup == "close" and ROBOT is not None:
        shutdown_sdk(ROBOT)
        ROBOT = None
    print("closed", flush=True)
    if args.cleanup == "os-exit":
        import os
        import sys

        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(0)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
