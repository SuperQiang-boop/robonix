"""RK3588 planning only. No driver, SDK, velocity publisher or goal relay."""
import array
import json
from rcl_interfaces.msg import Log
from control.planning import Approach, Timing, NAVIGATION_PREFIX
from control.stop_marker import MarkerArray, show_stop
import math
import os

import numpy as np
import yaml
from PIL import Image
import time
import uuid
from pathlib import Path as FilePath

import rclpy
from geometry_msgs.msg import PolygonStamped, PoseStamped, Twist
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
MAX_RETRIES = 3
RETRYABLE = {'no TEB output', 'TEB output stale', 'TEB 小速度未起步', 'no path'}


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
        self.markers = self.create_publisher(MarkerArray, '/cad_teb/scan_stop', 1)
        self.create_subscription(PolygonStamped, '/cad_teb/region',
                                 lambda m: self.record('/cad_teb/region', m), 1)
        self.path = self.create_publisher(Path, TEB+'path', 1)
        # Mirror preview paths without adding a consumer to TEB's guarded input.
        self.display = self.create_publisher(Path, '/cad_teb/display_path', 1) if os.getenv('G1_CAD_AUTO') != '1' else None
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
            self.path_outputs += 1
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

    def plan(self, goal, region=None, corrections=0):
        pose = self.data['/baselink2map'][1].pose.pose
        p, g = pose.position, goal.position
        points = self.grid.plan((p.x, p.y), (g.x, g.y))
        path = route_message(p, goal, points, self.get_clock().now().to_msg())
        route = [(pt.pose.position.x, pt.pose.position.y) for pt in path.poses]
        approach = Approach(pose, goal, self.grid, route, region)
        approach.corrections = corrections
        if not self.valid():
            raise ValueError('stale data after planning')
        self.approach = approach
        self.data.pop(TEB+'cmd_vel', None)
        self.path.publish(path)
        if self.display is not None:
            self.display.publish(path)
        self.path_at = time.monotonic()
        self.path_outputs = 0
        return len(points)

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
                region = None
                sample = self.data.pop('/cad_teb/region', None)
                if self.live and sample and sample[1].header == req.goal.header:
                    from scene_service.geometry import point_in_polygon
                    region = [(p.x, p.y) for p in sample[1].polygon.points]
                    if (time.monotonic()-sample[0] > 1. or not 3 <= len(region) <= 256
                            or not all(math.isfinite(v) for pt in region for v in pt)
                            or not point_in_polygon(*dest, region)):
                        raise ValueError('invalid region for goal')
                count = self.plan(goal, region)
                self.retries = 0
                self.retry_at = None
                self.log_at = 0.
                self.stats = Timing()
                self.started = self.report_at = time.monotonic()
                self.run_id = uuid.uuid4().hex
                self.state = 'RUNNING'
                self.detail = (f'{NAVIGATION_PREFIX} {count} A* cells' if self.live else
                               f'preview only, {count} A* cells; no motion')
                if region:
                    self.detail += ' region'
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
        stopped = self.live and self.retry_at is not None and self.pending is None
        self.retry_at = None
        if self.live and terminal == 'FAILED' and reason in RETRYABLE and not self.approach.steering.turning:
            if self.retries < MAX_RETRIES:
                self.retries += 1
                self.retry_at = time.monotonic() + .6
                reason = f'{reason}，停车重新规划 {self.retries}/{MAX_RETRIES}'
            else:
                reason = f'重试 {self.retries} 次后仍失败：{reason}'
        self.terminal = terminal
        self.detail = reason
        self.get_logger().info(f'{self.run_id} {self.state if self.retry_at else terminal} {reason} {self.stats.report()}')
        if stopped:
            self.state = terminal
        elif self.pending is None:
            self.pending = self.stop.call_async(Trigger.Request())
            self.cancel_at = time.monotonic()

    def cancel(self, req, res):
        if (self.state == 'RUNNING' and (not self.pending or self.retry_at is not None)
                and req.run_id in ('', self.run_id)):
            self.finish('cancel requested', 'CANCELED')
            res.accepted, res.detail = True, self.detail
        else:
            res.detail = 'no matching active run'
        return res

    def monitor(self):
        if self.state != 'RUNNING':
            return
        now = time.monotonic()
        if self.live and self.retry_at is not None:
            if not self.valid():
                self.finish('navigation input lost')
                return
            reason = self.approach.check_pose_and_scan(
                self.data['/baselink2map'][1].pose.pose, self.data['/cad_scan_fusion'][1].ranges)
            if reason:
                self.finish(reason)
                return
        if self.pending:
            if self.pending.done():
                try:
                    if self.pending.result().success and now-self.cancel_at < 1:
                        self.pending = None
                        if self.retry_at is None:
                            self.state = self.terminal
                        return
                except Exception as exc:
                    self.get_logger().error(str(exc))
            elif now-self.cancel_at < 1:
                return
            self.state, self.detail = 'FAILED', 'TEB cancel unconfirmed; locked'
            return
        if self.live and self.retry_at is not None:
            if now >= self.retry_at:
                self.retry_at = None
                self.replan()
            return
        if now - self.report_at >= 1:
            sample = self.data.get(TEB+'cmd_vel')
            raw = ''
            if sample:
                v = sample[1]
                raw = f' raw_vx={v.linear.x:.4f} raw_wz={v.angular.z:.4f}'
            self.get_logger().info(f'{self.run_id} {self.stats.report()}{raw}')
            self.report_at = now
        if not self.live and now-self.started > 10:
            self.finish(f'navigation timeout after {now-self.started:.2f} s')
            return
        if not self.valid():
            self.finish('navigation input lost')
            return
        if TEB+'cmd_vel' not in self.data:
            if now-self.path_at > (1.5 if self.live and not self.stats.count else 1.0):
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

    def replan(self):
        old = self.approach
        p = self.data['/baselink2map'][1].pose.pose.position
        self.detail = '等待新路径的 TEB 输出'
        try:
            count = self.plan(old.goal, old.region, old.corrections)
        except ValueError as exc:
            self.finish('no path' if str(exc) == 'no path' else f'replan failed at ({p.x:.3f},{p.y:.3f}): {exc}')
            return
        self.get_logger().info(
            f'{self.run_id} replan at ({p.x:.3f},{p.y:.3f}) {count} A* cells after {old.steering.mode}')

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
        steering = self.approach.steering
        was_paused = steering.away is not None
        result = self.approach.update(odom.pose.pose, scan.ranges, cmd, now, pose_at, at)
        if self.approach.diagnostic and (now >= self.log_at or isinstance(result, str)
                                         or self.approach.replan_at is not None):
            self.get_logger().info(f'{self.run_id} {steering.mode} {self.approach.diagnostic}')
            self.log_at = now + .25
        if steering.away is not None and (not was_paused or isinstance(result, str)):
            pos = odom.pose.pose.position
            dest = self.approach.route[-1]
            self.get_logger().info(
                f'{self.run_id} xy=({pos.x:.3f},{pos.y:.3f}) goal_m={math.dist((pos.x, pos.y), dest):.3f} '
                f'remaining_m={self.approach.remaining:.3f} best_m={steering.best:.3f} '
                f'cursor={self.approach.cursor}')
        if isinstance(result, str):
            self.finish(result, 'SUCCEEDED' if result == '已到达' else 'FAILED')
            if result == 'scan clearance' and all(map(math.isfinite, scan.ranges)):
                show_stop(self, self.markers, scan)
            return
        if self.approach.replan_at is not None and pose_at >= self.approach.replan_at:
            self.replan()
            return
        if self.path_outputs < 2 and any(result):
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
