"""RK3588 planning only. No driver, SDK, velocity publisher or goal relay."""
import array
import json
from rcl_interfaces.msg import Log
from control.planning import Approach, Timing, NAVIGATION_PREFIX
import math
import os

import numpy as np
import yaml
from PIL import Image
import time
import uuid
from pathlib import Path as FilePath

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from navigation.srv import Navigate, GetNavigationStatus, CancelNavigation
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32
from std_srvs.srv import Trigger

from grid_plan import Grid, PLANNING_RADIUS_M

ROOT = '/robonix/service/navigation/navigate'
TEB = '/teb_check/'


def route_message(start, goal, points, stamp):
    path = Path()
    path.header.frame_id = 'map'
    path.header.stamp = stamp
    coords = [(start.x, start.y)] + points[1:-1] + [(goal.position.x, goal.position.y)]
    for (x, y), (a, b) in zip(coords, coords[1:]):
        p = PoseStamped(header=path.header)
        p.pose.position.x, p.pose.position.y = x, y
        angle = math.atan2(b-y, a-x) / 2
        p.pose.orientation.z, p.pose.orientation.w = math.sin(angle), math.cos(angle)
        path.poses.append(p)
    path.poses.append(PoseStamped(header=path.header, pose=goal))
    return path


class Preview(Node):
    def __init__(self, grid):
        super().__init__('cad_teb_preview')
        self.grid = grid
        self.data = {}
        self.run_id = ''
        self.state = ''
        self.detail = ''
        self.pending = None
        self.path = self.create_publisher(Path, TEB+'path', 1)
        self.stop = self.create_client(Trigger, TEB+'cancel_planning')
        for topic, cls in [('/baselink2map', Odometry), ('/cad_scan_fusion', LaserScan),
                           ('/localization_3d_confidence', Float32), (TEB+'cmd_vel', Twist)]:
            self.create_subscription(cls, topic, lambda m, k=topic: self.record(k, m),
                                     qos_profile_sensor_data)
        self.create_service(Navigate, ROOT, self.navigate)
        self.create_service(GetNavigationStatus, ROOT+'/status', self.status)
        self.create_service(CancelNavigation, ROOT+'/cancel', self.cancel)
        self.live = os.getenv('G1_CAD_AUTO') == '1'
        self.create_subscription(Log, '/rosout', self.optimization, qos_profile_sensor_data)
        self.create_timer(.05, self.monitor)

    def optimization(self, msg):
        if self.state == 'RUNNING' and msg.name == 'teb_check':
            self.stats.optimization(msg.msg)

    def publish_grid(self, yaml_path):
        cfg = yaml.safe_load(yaml_path.read_text())
        with Image.open(yaml_path.parent / cfg['image']) as image:
            pixels = np.asarray(image)[::-1]
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.header.stamp = grid.info.map_load_time = self.get_clock().now().to_msg()
        grid.info.height, grid.info.width = pixels.shape
        grid.info.resolution = cfg['resolution']
        grid.info.origin.position.x, grid.info.origin.position.y = cfg['origin'][:2]
        grid.info.origin.orientation.w = 1.
        occupied = pixels < 255 * (1 - cfg['occupied_thresh'])
        free = pixels > 255 * (1 - cfg['free_thresh'])
        grid.data = array.array('b', np.where(occupied, 100, np.where(free, 0, -1)).astype('int8').tobytes())
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.grid_pub = self.create_publisher(OccupancyGrid, '/map_2d', qos)
        self.grid_pub.publish(grid)

    def record(self, topic, msg):
        now = time.monotonic()
        if topic == TEB+'cmd_vel' and self.state == 'RUNNING' and not self.pending:
            self.stats.output(now)
        self.data[topic] = now, msg

    def valid(self):
        now = time.monotonic()
        for topic in ['/baselink2map', '/cad_scan_fusion', '/localization_3d_confidence']:
            if topic not in self.data or now - self.data[topic][0] > .4:
                return False
        pose = self.data['/baselink2map'][1]
        scan = self.data['/cad_scan_fusion'][1]
        for msg in (pose, scan):
            stamp = msg.header.stamp
            if abs(time.time()-stamp.sec-stamp.nanosec*1e-9) > .6:
                return False
        consumers = [info.node_name for info in self.get_subscriptions_info_by_topic(TEB+'path')]
        # RViz displays the path alongside the only planner allowed to consume it.
        if consumers.count('teb_check') != 1 or set(consumers) - {'teb_check', 'rviz', 'rviz2'}:
            return False
        return (pose.header.frame_id == 'map' and scan.header.frame_id == 'livox_frame'
                and len(scan.ranges) == 384 and .8 <= self.data['/localization_3d_confidence'][1].data <= 1
                and self.stop.service_is_ready())

    def navigate(self, req, res):
        if self.state == 'RUNNING' or self.pending:
            res.detail = 'busy or cancel unconfirmed'
        elif not self.valid():
            res.detail = 'pose, CAD or isolated TEB unavailable'
        else:
            goal = req.goal.pose
            q = goal.orientation
            start = self.data['/baselink2map'][1].pose.pose.position
            xy = (start.x, start.y)
            dest = (goal.position.x, goal.position.y)
            try:
                if (req.goal.header.frame_id != 'map' or not .98 < math.hypot(q.x,q.y,q.z,q.w) < 1.02
                        or not all(map(math.isfinite, (*xy, *dest, goal.position.z)))):
                    raise ValueError('invalid map goal')
                points = self.grid.plan(xy, dest)
                if not self.valid():
                    raise ValueError('stale data after planning')
                path = route_message(start, goal, points, self.get_clock().now().to_msg())
                self.data.pop(TEB+'cmd_vel', None)
                self.approach = Approach(self.data['/baselink2map'][1].pose.pose, goal, self.grid)
                self.stats = Timing()
                self.started = self.report_at = time.monotonic()
                self.path.publish(path)
                self.run_id = uuid.uuid4().hex
                self.state = 'RUNNING'
                self.detail = (f'{NAVIGATION_PREFIX} {len(points)} A* cells' if self.live else
                               f'preview only, {len(points)} A* cells; no motion')
                res.accepted, res.run_id, res.detail = True, self.run_id, self.detail
            except ValueError as exc:
                res.detail = str(exc)
        self.get_logger().info(f'Navigate {res.accepted} {res.detail}')
        return res

    def status(self, req, res):
        if self.run_id and req.run_id in ('', self.run_id):
            res.known, res.state, res.detail = True, self.state, self.detail
        else:
            res.detail = 'unknown run_id'
        return res

    def finish(self, reason, terminal='FAILED'):
        self.terminal = terminal
        self.get_logger().info(f'{self.run_id} {terminal} {reason} {self.stats.report()}')
        self.detail = reason
        self.pending = self.stop.call_async(Trigger.Request())
        self.cancel_at = time.monotonic()

    def cancel(self, req, res):
        if self.state == 'RUNNING' and not self.pending and req.run_id in ('', self.run_id):
            self.finish('cancel requested', 'CANCELED')
            res.accepted, res.detail = True, self.detail
        else:
            res.detail = 'no matching active run'
        return res

    def monitor(self):
        if self.state != 'RUNNING':
            return
        now = time.monotonic()
        if self.pending:
            if self.pending.done():
                try:
                    if self.pending.result().success and now-self.cancel_at < 1:
                        self.state = self.terminal
                        self.pending = None
                        return
                except Exception as exc:
                    self.get_logger().error(str(exc))
            elif now-self.cancel_at < 1:
                return
            self.state, self.detail = 'FAILED', 'TEB cancel unconfirmed; locked'
            return
        if now - self.report_at >= 1:
            self.get_logger().info(f'{self.run_id} {self.stats.report()}')
            self.report_at = now
        if not self.valid() or now-self.started > (35 if self.live else 10):
            self.finish('timeout or input lost')
            return
        if not self.stats.count:
            if now-self.started > (1.5 if self.live else 1.0):
                self.finish('no TEB output')
            return
        at, m = self.data[TEB+'cmd_vel']
        cmd = (m.linear.x, m.linear.y, m.angular.z)
        if not all(math.isfinite(v) for v in cmd):
            self.finish('invalid TEB command')
        elif self.live:
            self.drive(now, at, cmd)
        elif max(now-at, self.stats.max_gap) > 1.:
            self.finish('TEB output stale')
        elif now-self.started >= 5 and self.stats.count >= 2:
            self.finish('规划预览成功，未执行移动，未验证到达 ' + self.stats.report(), 'SUCCEEDED')
        else:
            self.detail = f'preview only vx={cmd[0]:.3f} wz={cmd[2]:.3f} {self.stats.report()}'

    def drive(self, now, at, cmd):
        pose_at, odom = self.data['/baselink2map']
        scan_at, scan = self.data['/cad_scan_fusion']
        q = odom.pose.pose.orientation
        try:
            temp = int(FilePath('/sys/class/thermal/thermal_zone0/temp').read_text())
        except (ValueError, OSError):
            temp = -1
        if (not 0 < temp < 85000 or now-min(pose_at, scan_at) > .3 or
                not .98 < math.hypot(q.x,q.y,q.z,q.w) < 1.02 or
                self.count_publishers(TEB+'cmd_vel') != 1):
            self.finish('temperature, pose, scan or TEB unavailable')
            return
        result = self.approach.update(odom.pose.pose, scan.ranges, cmd, now, pose_at, at)
        if isinstance(result, str):
            self.finish(result, 'SUCCEEDED' if result == '已到达' else 'FAILED')
            return
        if self.stats.count < 2 and any(result):
            return
        self.detail = json.dumps(dict(run=self.run_id, velocity=result, stamp=time.time(),
                                      age=now-at, mode=self.approach.steering.mode))


if __name__ == '__main__':
    grid = Grid.load(FilePath('5l_lab/map.yaml'), PLANNING_RADIUS_M)
    rclpy.init()
    node = Preview(grid)
    if os.environ['ROS_DOMAIN_ID'] == '87':
        node.publish_grid(FilePath('5l_lab/map.yaml'))
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
