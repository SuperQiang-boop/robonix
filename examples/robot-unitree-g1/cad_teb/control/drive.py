"""Single chassis publisher for explicitly enabled G1 navigation."""
import json
import math
import threading
import time
from pathlib import Path

from geometry_msgs.msg import Twist
from navigation.srv import CancelNavigation, GetNavigationStatus
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data

from .planning import NAVIGATION_PREFIX


def command(packet, run, now):
    x, y, w = packet['velocity']
    delay = now - packet['stamp']
    if (packet['run'] != run or not -.05 <= delay <= .18 or
            not 0 <= packet['age'] <= 2. or
            not (0 <= x and math.hypot(x, y) <= .250001 and abs(y) <= .15 and abs(w) <= .30)):
        raise ValueError('expired or invalid TEB command')
    if packet['age'] + max(delay, 0.) > .30:
        return 0., 0., 0.
    return x, y, w


class Drive:
    def __init__(self, node, clients, pulse):
        self.node = node
        self.status_client = clients['navigate/status']
        self.cancel_client = clients['navigate/cancel']
        self.pulse = Path(pulse)
        self.lock = threading.RLock()
        self.run = ''
        self.failed = {}
        self.manual_until = self.block_until = self.feedback = self.scan = 0.
        self.late = False
        self.pause_reason = None
        self.scan_age = 0.
        self.epoch = 0
        self.pub = node.create_publisher(Twist, '/g1_manual/limited_twist', 1)
        node.create_subscription(Twist, '/g1_manual/request', self.manual, 1)
        node.create_subscription(Odometry, '/g1_standby/odom', self.odom, qos_profile_sensor_data)
        node.create_subscription(LaserScan, '/cad_scan_fusion', self.obstacle, qos_profile_sensor_data)
        node.create_timer(.05, self.tick)

    def odom(self, msg):
        self.feedback = time.monotonic()

    def obstacle(self, msg):
        stamp = msg.header.stamp
        age = time.time()-stamp.sec-stamp.nanosec*1e-9
        with self.lock:
            self.scan_age = age
            reason = ''
            if msg.header.frame_id != 'livox_frame' or len(msg.ranges) != 384:
                reason = f'invalid scan frame={msg.header.frame_id} rays={len(msg.ranges)}'
            elif not all(math.isfinite(r) for r in msg.ranges):
                reason = 'nonfinite scan range'
            elif min(msg.ranges) <= .5:
                reason = f'scan clearance {min(msg.ranges):.3f} m'
            elif not -.05 <= age < .6:
                reason = f'invalid scan age {age:.3f} s'
            if reason:
                self.scan = 0.
                self.late = False
                if self.run or self.manual_until:
                    self.abort(reason)
                else:
                    self.epoch += 1
                return
            now = time.monotonic()
            if self.run and now-self.scan >= (.50 if self.late else .30):
                self.abort('fresh scan timeout')
            self.late = age >= .38
            if self.late:
                if self.run or self.manual_until:
                    self.zero('late scan')
            else:
                self.scan = now

    def interlock(self, *, running=False):
        now = time.monotonic()
        try:
            age = time.time()-self.pulse.stat().st_mtime
        except OSError:
            return 'STOP panel unavailable'
        if not -.05 <= age < .22:
            return 'STOP heartbeat expired'
        if now < self.block_until:
            return 'motion blocked'
        if now-self.feedback >= .25:
            return 'chassis feedback expired'
        if self.pub.get_subscription_count() != 1 or self.node.count_publishers('/g1_manual/limited_twist') != 1:
            return 'chassis connection count'
        if now-self.scan >= (.50 if running and self.late else .30):
            return 'fresh scan timeout'
        if self.late and not running:
            return 'late scan'
        return ''

    def ready(self, *, running=False):
        return not self.interlock(running=running)

    def admission(self, epoch):
        # Only the gRPC thread waits. Keep ROS callbacks free to deliver STOP and scans.
        deadline = time.monotonic() + .25
        while True:
            with self.lock:
                if self.run or self.manual_until or self.epoch != epoch:
                    return 'active task or interlock changed'
                reason = self.interlock()
                if reason != 'late scan' or time.monotonic() >= deadline:
                    return reason
            time.sleep(.01)

    def zero(self, reason='stop', age=None):
        self.pub.publish(Twist())
        if self.run and reason != self.pause_reason:
            self.pause_reason = reason
            timing = '' if age is None else f' command_age_ms={age*1000:.1f}'
            self.node.get_logger().info(
                f'{self.run} zero={reason} scan_delay_ms={self.scan_age*1000:.1f}{timing}')

    def manual(self, msg):
        with self.lock:
            x, y, w = msg.linear.x, msg.linear.y, msg.angular.z
            self.epoch += 1
            if self.run:
                self.abort('manual override')
                return
            if (not self.ready() or not (math.hypot(x, y) <= .25 and abs(y) <= .15 and abs(w) <= .3)
                    or x == y == w == 0):
                self.zero()
                self.manual_until = 0.
                self.block_until = max(self.block_until, time.monotonic()+.35)
                return
            self.manual_until = time.monotonic()+.18
            self.pub.publish(msg)

    def start(self, run, epoch):
        with self.lock:
            if self.run or self.manual_until or self.epoch != epoch or not self.ready():
                return False
            self.pause_reason = None
            self.run = run
            self.future = None
            self.last = self.started = time.monotonic()
            self.moving = False
            return True

    def abort(self, reason):
        with self.lock:
            self.epoch += 1
            self.zero(reason)
            run, self.run = self.run, ''
            self.manual_until = 0.
            self.block_until = time.monotonic()+1.2
            if run:
                self.failed = {run: reason}
                self.node.get_logger().warning(f'{run} stopped: {reason}')
                try:
                    self.cancel_client.call_async(CancelNavigation.Request(run_id=run))
                except Exception as exc:
                    self.block_until = math.inf
                    self.node.get_logger().error(f'{run} cancel failed, motion locked: {exc}')

    def tick(self):
        with self.lock:
            try:
                self.poll()
            except Exception as exc:
                self.abort(str(exc))

    def poll(self):
        now = time.monotonic()
        if self.manual_until and (now >= self.manual_until or not self.ready()):
            self.abort('manual input lost')
        if not self.run:
            return
        reason = self.interlock(running=True)
        if reason or now-self.last > .23 or now-self.started > 36:
            self.abort(reason or 'planner timeout')
            return
        if self.future:
            if not self.future.done():
                return
            reply = self.future.result()
            if not reply.known:
                self.abort('unknown navigation task')
                return
            if reply.state != 'RUNNING':
                self.zero(reply.state)
                self.run = ''
                self.block_until = now+.4
                return
            self.last = now
            if reply.detail.startswith('{'):
                packet = json.loads(reply.detail)
                wall = time.time()
                x, y, w = command(packet, self.run, wall)
                self.moving = True
                if self.late or x == y == w == 0:
                    age = packet['age'] + max(0., wall-packet['stamp'])
                    reason = 'late scan' if self.late else (
                        'TEB age' if age > .30 else packet.get('mode', 'planner zero'))
                    self.zero(reason, age)
                else:
                    self.pause_reason = None
                    out = Twist()
                    out.linear.x, out.linear.y, out.angular.z = x, y, w
                    self.pub.publish(out)
            else:
                self.zero(reply.detail)
                if self.moving and reply.detail.startswith(NAVIGATION_PREFIX):
                    self.abort('planner reset')
                    return
        self.future = self.status_client.call_async(
            GetNavigationStatus.Request(run_id=self.run))
