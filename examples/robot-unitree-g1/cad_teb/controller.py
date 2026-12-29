#!/usr/bin/env python3
"""HOLD-gated low-speed trial controller for the G1.

This is logs/free-USk3tC/pivot-control.py moved into a module: same topics,
same limits, with the decision logic in cad_teb/control/trial.py and an
explicit shutdown path. It is the trial controller (direct SDK velocity
calls, no cmd_vel_relay); the final relay path is still P2 work.

Run on the RK3588 inside the navigation container after sourcing ROS:

    python3 -m cad_teb.controller --interface enP4p65s0 --max-seconds 600

By default only read the SDK mode. Motion requires --enable-motion,
a matching --map, a clear corridor, the empty HOLD check, a
fresh map-frame goal, a path whose endpoints match the pose and goal, and
HOLD being pressed. It sends zero and requests TEB cancel on every stop,
including interpreter exit and SIGINT/SIGTERM.
"""

import argparse
import os
import signal
import sys
import time
from pathlib import Path as FilePath

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger

from .control.trial import Trial


def make_robot(interface):
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient

    ChannelFactoryInitialize(0, interface)
    robot = LocoClient()
    robot.SetTimeout(.5)
    robot.Init()
    return robot


def close_sdk(robot):
    """Close SDK channels before interpreter exit.

    unitree-sdk2py 1.0.1 has no public shutdown. Leaving its channels and
    ChannelFactory singleton for interpreter teardown segfaulted in about
    30% of probe runs (exit_probe.py); closing them explicitly did not.
    The field attribute names are version-specific; the probe should be
    rerun after an SDK upgrade.
    """
    import gc

    from unitree_sdk2py.core.channel import ChannelFactory

    if robot is not None:
        stub = getattr(robot, '_ClientBase__stub', None)
        if stub is not None:
            recv = getattr(stub, '_ClientStub__recvChannel', None)
            send = getattr(stub, '_ClientStub__sendChannel', None)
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


class TrialApp:
    def __init__(self, node, robot, grid):
        self.node = node
        self.robot = robot
        self.clock = time.monotonic
        self.wall_clock = time.time
        self.cancel_futures = []
        self.cancel_client = node.create_client(Trigger, '/teb_polar_node/cancel_planning')
        self.status_publisher = node.create_publisher(String, '/lab_trial/status', 1)
        self.trial = Trial(
            clock=self.clock,
            send=self.send,
            cancel=self.request_cancel,
            cancel_ready=self.cancel_client.service_is_ready,
            count_publishers=node.count_publishers,
            temperature=self.read_temperature,
            clear_segment=grid.clear_segment if grid else None,
            log=lambda *args: print(*args, flush=True),
            wall_clock=self.wall_clock,
        )
        self._closed = False
        self._tick_timer = None
        self._report_timer = None
        self._subscriptions = [
            node.create_subscription(Bool, '/lab_trial/cmd_vel_pause',
                                     lambda msg: self.trial.receive('hold', msg), 1),
            node.create_subscription(PoseStamped, '/goal_pose',
                                     lambda msg: self.trial.receive('goal', msg), 1),
            node.create_subscription(Path, '/global_planner/path',
                                     lambda msg: self.trial.receive('path', msg), 1),
            node.create_subscription(Twist, '/lab_preview/cmd_vel',
                                     lambda msg: self.trial.receive('cmd', msg), 1),
            node.create_subscription(LaserScan, '/cad_scan_fusion',
                                     lambda msg: self.trial.receive('scan', msg), qos_profile_sensor_data),
            node.create_subscription(Odometry, '/baselink2map',
                                     lambda msg: self.trial.receive('pose', msg), qos_profile_sensor_data),
            node.create_subscription(Float32, '/localization_3d_confidence',
                                     lambda msg: self.trial.receive('quality', msg), qos_profile_sensor_data),
        ]

    def read_temperature(self):
        with open('/sys/class/thermal/thermal_zone0/temp') as f:
            return int(f.read())

    def send(self, x, y, w):
        try:
            rc = self.robot.SetVelocity(x, y, w, 1.0)
        except Exception as exc:
            print('sdk send error:', exc, flush=True)
            return 1
        print(self.wall_clock(), x, y, w, rc, flush=True)
        return rc

    def request_cancel(self):
        if not self.cancel_client.service_is_ready():
            self.trial.cancel_result(False)
            print('cancel requested but service not ready', flush=True)
            return
        self.cancel_futures = [f for f in self.cancel_futures if not f.done()]
        self.cancel_futures.append(self.cancel_client.call_async(Trigger.Request()))
        print('cancel requested', flush=True)

    def collect_cancels(self):
        done = [f for f in self.cancel_futures if f.done()]
        for future in done:
            try:
                response = future.result()
                self.trial.cancel_result(response.success)
                print('cancel:', response.success, response.message, flush=True)
            except Exception as exc:
                self.trial.cancel_result(False)
                print('cancel error:', exc, flush=True)
        self.cancel_futures = [f for f in self.cancel_futures if not f.done()]

    def report(self):
        self.collect_cancels()
        self.status_publisher.publish(String(data=self.trial.status_text()))

    def preflight(self, wait=3.0):
        deadline = self.clock() + wait
        while rclpy.ok() and self.clock() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.05)
        issue = self.trial.preflight_issue()
        if issue is not None:
            raise RuntimeError('preflight: ' + issue)
        if self.robot.GetFsmId() != (0, 801):
            raise RuntimeError('mode')
        if (self.node.count_publishers('/lab_trial/cmd_vel_pause') != 1
                or self.node.count_publishers('/lab_preview/cmd_vel') != 1):
            raise RuntimeError('publisher count')
        if (any(info.node_name not in ('g1_hold_check', 'p0_check')
                for info in self.node.get_subscriptions_info_by_topic('/lab_preview/cmd_vel'))
                or self.node.get_node_names().count('g1_hold_check') != 1):
            raise RuntimeError('other subscriber')
        self.trial.reset_checks()

    def run(self, seconds, stop_requested):
        began = self.clock()
        self._tick_timer = self.node.create_timer(.05, self.trial.tick)
        self._report_timer = self.node.create_timer(.1, self.report)
        try:
            while rclpy.ok() and not stop_requested() and self.clock() - began < seconds:
                rclpy.spin_once(self.node, timeout_sec=.05)
        finally:
            self.trial.shutdown()

    def wait_for_cancels(self, timeout=1.0):
        if not self.cancel_futures:
            return
        deadline = self.clock() + timeout
        while rclpy.ok() and self.clock() < deadline and any(not f.done() for f in self.cancel_futures):
            rclpy.spin_once(self.node, timeout_sec=.05)
        self.collect_cancels()
        pending = sum(not f.done() for f in self.cancel_futures)
        if pending:
            self.trial.cancel_result(False)
            print('cancel still pending:', pending, flush=True)
        self.cancel_futures = []

    def shutdown(self):
        if self._closed:
            return
        self._closed = True
        self.trial.shutdown()
        self.wait_for_cancels()
        if self._tick_timer is not None:
            self._tick_timer.cancel()
        if self._report_timer is not None:
            self._report_timer.cancel()
        self.node.destroy_node()
        rclpy.try_shutdown()
        close_failed = False
        try:
            close_sdk(self.robot)
        except Exception as exc:
            close_failed = True
            print('sdk close error:', exc, flush=True)
        self.robot = None
        print('closed', flush=True)
        return bool(self.trial.fault or close_failed)


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', type=FilePath, help='matching trinary grid YAML for guarded trials')
    parser.add_argument('--enable-motion', action='store_true', help='allow HOLD-gated SDK writes')
    parser.add_argument('--interface', default=os.environ.get('G1_ROBOT_INTERFACE', 'enP4p65s0'))
    parser.add_argument('--max-seconds', type=float, default=600.)
    parser.add_argument('--exit-mode', choices=('clean', 'os-exit'), default='clean',
                        help='clean closes SDK channels and lets Python exit; os-exit skips interpreter teardown')
    args = parser.parse_args(argv)
    if args.enable_motion and args.map is None:
        parser.error('--enable-motion requires --map')
    return args


def main(argv=None):
    args = parse_args(argv)
    grid = None
    if args.enable_motion:
        from .grid_plan import Grid
        grid = Grid.load(args.map, .35)
    stop_requested = False

    def handle_signal(signum, frame):
        nonlocal stop_requested
        stop_requested = True

    rclpy.init()
    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            signal.signal(sig, handle_signal)
        except ValueError:
            pass
    node = rclpy.create_node('g1_hold_check')
    robot = None
    app = None
    code = 0
    try:
        robot = make_robot(args.interface)
        app = TrialApp(node, robot, grid)
        if args.enable_motion:
            app.preflight()
            print('LOCKED until button test', flush=True)
            app.run(args.max_seconds, lambda: stop_requested)
        else:
            # Never spin trial subscriptions or start the motion timer in read-only mode.
            mode = robot.GetFsmId()
            print('read-only GetFsmId', mode, flush=True)
            if mode[0] != 0:
                raise RuntimeError('SDK mode query failed')
            deadline = time.monotonic() + args.max_seconds
            while not stop_requested and time.monotonic() < deadline:
                time.sleep(.05)
    except KeyboardInterrupt:
        print('interrupt', flush=True)
    except Exception as exc:
        print('controller error:', exc, flush=True)
        code = 1
    finally:
        if app is not None:
            if app.shutdown():
                code = 1
        else:
            try:
                close_sdk(robot)
            except Exception as exc:
                print('sdk close error:', exc, flush=True)
            node.destroy_node()
            rclpy.try_shutdown()
            print('closed', flush=True)
        if args.exit_mode == 'os-exit':
            sys.stdout.flush()
            sys.stderr.flush()
            os._exit(code)
    return code


if __name__ == '__main__':
    raise SystemExit(main())
