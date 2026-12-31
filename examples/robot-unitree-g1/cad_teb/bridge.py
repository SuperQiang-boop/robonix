"""Expose the CAD map or isolated planning services via the existing Robonix contracts."""
import json
import math
import os
import threading
import time

import grpc
import map_pb2
import navigation_pb2
import rclpy
import robonix_contracts_pb2_grpc as contracts
from geometry_msgs.msg import Point32, PolygonStamped, PoseWithCovarianceStamped
from map.msg import MapLifecycle
from nav_msgs.msg import OccupancyGrid, Odometry
from navigation.srv import Navigate, GetNavigationStatus, CancelNavigation
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from robonix_api import Service, Ok, Err
from std_msgs.msg import Float32

from control.steering import yaw
from control.planning import NAVIGATION_PREFIX

role = os.environ['ROBONIX_CAPABILITY_ID']
kind = {'mapping': 'map', 'cad_teb': 'navigation'}[role]
ns = 'robonix/service/' + kind
service = Service(id=role, namespace=ns)
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
services = {'navigate': Navigate, 'navigate/status': GetNavigationStatus,
            'navigate/cancel': CancelNavigation}
topics = {'occupancy_grid': '/map_2d', 'pose': '/cad_teb/pose',
          'pointcloud': '/map', 'lifecycle': '/cad_teb/lifecycle'}


class Bridge:
    def __init__(self):
        self.channel = None
        self.token = None
        self.active = False
        self.drive = None
        self.node = None
        self.grid = None
        self.pose = None
        self.quality_at = 0.
        self.clients = {}
        self.declared = False

    def valid(self):
        now = time.monotonic()
        return self.pose and now - self.pose[0] < .35 and now - self.quality_at < .35

    def quality(self, msg):
        self.quality_at = time.monotonic() if .8 <= msg.data <= 1. else 0.

    def position(self, msg):
        p = msg.pose.pose
        q = p.orientation
        stamp = msg.header.stamp
        if (msg.header.frame_id != 'map' or abs(time.time()-stamp.sec-stamp.nanosec*1e-9) > .5
                or not math.isfinite(math.hypot(p.position.x, p.position.y))
                or not .98 < math.hypot(q.x, q.y, q.z, q.w) < 1.02):
            self.pose = None
            return
        self.pose = time.monotonic(), p
        if self.active and self.valid():
            self.pose_pub.publish(PoseWithCovarianceStamped(header=msg.header, pose=msg.pose))

    def receive_grid(self, msg):
        info = msg.info
        self.grid = msg if (msg.header.frame_id == 'map' and
                            (info.width, info.height) == (857, 997) and
                            abs(info.resolution - .05) < 1e-6 and
                            abs(info.origin.position.x + 21.30) < 1e-5 and
                            abs(info.origin.position.y + 14.20) < 1e-5 and
                            len(msg.data) == info.width * info.height) else None

    def ready(self):
        if kind == 'map':
            return self.grid is not None and self.valid() and self.node.count_publishers('/map_2d') == 1
        return (self.thread.is_alive() and self.clients.keys() == services.keys()
                and all(c.service_is_ready() for c in self.clients.values()))

    def open(self):
        if kind == 'navigation' and os.getenv('G1_LAPTOP') == '1':
            self.channel = grpc.insecure_channel('127.0.0.1:50189',
                options=(('grpc.enable_retries', 0), ('grpc.enable_http_proxy', 0)))
            grpc.channel_ready_future(self.channel).result(timeout=10)
            self.clients = {
                'navigate': contracts.RobonixServiceNavigationNavigateStub(self.channel).Navigate,
                'navigate/status': contracts.RobonixServiceNavigationNavigateStatusStub(self.channel).GetNavigationStatus,
                'navigate/cancel': contracts.RobonixServiceNavigationNavigateCancelStub(self.channel).CancelNavigation,
            }
            self.active = True
            return
        self.node = n = rclpy.create_node('cad_teb_' + kind)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(n)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        if kind == 'map':
            self.pose_pub = n.create_publisher(PoseWithCovarianceStamped, topics['pose'], 1)
            self.life = n.create_publisher(MapLifecycle, topics['lifecycle'], latched)
            n.create_subscription(OccupancyGrid, topics['occupancy_grid'], self.receive_grid, latched)
            n.create_subscription(Odometry, '/baselink2map', self.position, qos_profile_sensor_data)
            n.create_subscription(Float32, '/localization_3d_confidence', self.quality, qos_profile_sensor_data)
        else:
            self.region_pub = n.create_publisher(PolygonStamped, '/cad_teb/region', 1)
            self.clients = {k: n.create_client(s, '/'+ns+'/'+k) for k,s in services.items()}
            if self.pulse:
                from control.drive import Drive
                self.drive = Drive(n, self.clients, self.pulse)
        self.thread.start()
        deadline = time.monotonic()+12
        while not self.ready():
            if time.monotonic() > deadline:
                raise RuntimeError('waiting for ' + kind + ' inputs timed out')
            time.sleep(.05)
        if kind == 'map':
            if not self.declared:
                for key, topic in topics.items():
                    qos = 'transient_local' if key in ('lifecycle', 'occupancy_grid') else 'reliable'
                    service.declare_ros2_topic(ns+'/'+key, topic, qos=qos)
                self.declared = True
            self.life.publish(MapLifecycle(map_id=self.map_id, mode='localization', generation=0))
        self.active = True

    def close(self):
        self.active = False
        if self.channel:
            self.channel.close()
            self.channel = None
            self.clients.clear()
        if self.node:
            if self.drive:
                self.drive.abort('navigation shutdown')
                self.drive = None
            self.executor.shutdown()
            if self.thread.is_alive():
                self.thread.join(timeout=2)
            self.node.destroy_node()
            self.node = None
            self.grid = self.pose = None
            self.clients.clear()
        return Ok()

    def call(self, key, request, reply, region=None, context=None):
        if self.channel:
            metadata = []
            if key == 'navigate' and self.token:
                metadata.append(('g1-semantic', self.token))
                if region:
                    metadata.append(('g1-region', region))
            try:
                if key == 'navigate' and context is not None:
                    remaining = context.time_remaining()
                    if not context.is_active() or (remaining is not None and remaining <= 0):
                        return reply(detail='navigation request expired')
                    timeout = min(5., remaining) if remaining is not None else 5.
                    call = self.clients[key].future(request, timeout=timeout, metadata=metadata)
                    if not context.add_callback(call.cancel):
                        call.cancel()
                    return call.result()
                return self.clients[key](request, timeout=1, metadata=metadata)
            except grpc.FutureCancelledError:
                return reply(detail='navigation request cancelled')
            except grpc.RpcError as exc:
                return reply(detail=f'NX unavailable ({exc.code().name}), check status before retrying')
        drive = self.drive
        if drive and key == 'navigate/cancel':
            with drive.lock:
                if drive.run and request.run_id in ('', drive.run):
                    drive.zero('cancel requested')
                    drive.run = ''
                    drive.epoch += 1
                    drive.block_until = time.monotonic()+.5
        if not self.active or not self.thread.is_alive():
            return reply(detail='navigation unavailable')
        if key == 'navigate':
            if not self.ready():
                return reply(detail='navigation unavailable')
            if drive:
                epoch = drive.epoch
                reason = drive.admission(epoch)
                if reason:
                    return reply(detail=reason)
        elif not self.clients[key].service_is_ready():
            return reply(detail=f'{key} unavailable')
        srv = services[key]
        msg = srv.Request()
        if key == 'navigate':
            msg.goal.header.frame_id = request.goal.header.frame_id
            msg.goal.header.stamp = self.node.get_clock().now().to_msg()
            for field, names in [('position', 'xyz'), ('orientation', 'xyzw')]:
                for name in names:
                    setattr(getattr(msg.goal.pose, field), name, getattr(getattr(request.goal.pose, field), name))
            if region is not None:
                polygon = PolygonStamped(header=msg.goal.header)
                try:
                    points = json.loads(region)
                    if not isinstance(points, list) or not 3 <= len(points) <= 256:
                        raise ValueError
                    for x, y in points:
                        if not (math.isfinite(x) and math.isfinite(y) and max(abs(x), abs(y)) < 1000):
                            raise ValueError
                        polygon.polygon.points.append(Point32(x=float(x), y=float(y)))
                except (ValueError, TypeError, OverflowError):
                    return reply(detail='invalid region polygon')
                if self.region_pub.get_subscription_count() < 1:
                    return reply(detail='region planner unavailable')
                self.region_pub.publish(polygon)
                if not self.region_pub.wait_for_all_acked(rclpy.duration.Duration(seconds=.25)):
                    return reply(detail='region delivery timeout')
        else:
            msg.run_id = request.run_id
        event = threading.Event()
        future = self.clients[key].call_async(msg)
        future.add_done_callback(lambda _: event.set())
        if not event.wait(.35 if key == 'navigate/status' else 4):
            future.cancel()
            return reply(detail='RK3588 timeout; query status before retrying')
        result = future.result()
        if self.drive:
            if key == 'navigate' and result.accepted:
                reason = (self.drive.admission(epoch) if result.detail.startswith(NAVIGATION_PREFIX)
                          else 'planner mode mismatch')
                if (region is not None) != result.detail.endswith(' region'):
                    reason = 'planner region mismatch'
                if context is not None and not context.is_active():
                    reason = "navigation request expired"
                if reason or not self.drive.start(result.run_id, epoch):
                    self.clients['navigate/cancel'].call_async(CancelNavigation.Request(run_id=result.run_id))
                    return reply(detail=reason or 'interlock changed during start')
            if key == 'navigate/status' and request.run_id in self.drive.failed:
                return reply(known=True, state='FAILED', detail=self.drive.failed[request.run_id])
        return reply(**{k: getattr(result,k) for k in result.get_fields_and_field_types()})


bridge = Bridge()


@service.on_init
def init(cfg):
    if cfg.get('map_id') != '5l_lab':
        return Err('this preview requires 5l_lab')
    bridge.map_id = cfg['map_id']
    bridge.pulse = cfg.get('stop_pulse')
    bridge.token = cfg.get('semantic_token')
    if bridge.pulse and (not bridge.token or os.getenv('G1_ALLOW_MOTION') != 'true'
                         or os.getenv('ROS_DOMAIN_ID') != '87'):
        return Err('missing live G1 configuration')
    return Ok()


@service.on_activate
def activate():
    try:
        bridge.open()
        return Ok()
    except Exception as exc:
        bridge.close()
        return Err(str(exc))


service.on_deactivate(bridge.close)
service.on_shutdown(bridge.close)


class Mapping(contracts.RobonixServiceMapGetPoseServicer, contracts.RobonixServiceMapGetModeServicer):
    def GetPose(self, request, context):
        if not bridge.active or not bridge.ready():
            return map_pb2.GetPose_Response(detail='localization unavailable')
        p = bridge.pose[1]
        return map_pb2.GetPose_Response(ok=True, frame_id='map', x=p.position.x,
                                        y=p.position.y, theta=yaw(p.orientation))

    def GetMode(self, request, context):
        return map_pb2.GetMode_Response(ok=bridge.active and bool(bridge.ready()), mode='localization')


class Navigation(contracts.RobonixServiceNavigationNavigateServicer,
                 contracts.RobonixServiceNavigationNavigateStatusServicer,
                 contracts.RobonixServiceNavigationNavigateCancelServicer):
    def Navigate(self, request, context):
        metadata = dict(context.invocation_metadata()) if bridge.token else {}
        if bridge.token and metadata.get('g1-semantic') != bridge.token:
            return navigation_pb2.Navigate_Response(detail='use explicit semantic navigation only')
        return bridge.call('navigate', request, navigation_pb2.Navigate_Response, metadata.get('g1-region'), context)

    def GetNavigationStatus(self, request, context):
        return bridge.call('navigate/status', request, navigation_pb2.GetNavigationStatus_Response)

    def CancelNavigation(self, request, context):
        return bridge.call('navigate/cancel', request, navigation_pb2.CancelNavigation_Response)


if __name__ == '__main__':
    handler = Mapping() if kind == 'map' else Navigation()
    for key in (['get_pose', 'get_mode'] if kind == 'map' else services):
        service.attach_grpc_servicer(ns+'/'+key, handler)
    rclpy.init()
    try:
        service.run()
    finally:
        bridge.close()
        rclpy.try_shutdown()
