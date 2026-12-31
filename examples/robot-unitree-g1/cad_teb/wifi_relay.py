"""Carry a fixed set of preview ROS messages over authenticated SSH stdio."""
import array
import os
import struct
import subprocess
import sys
import threading
import time
import uuid

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PolygonStamped, PoseArray, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import CameraInfo, Image, LaserScan, PointCloud2
from std_msgs.msg import Float32
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray

CAM = '/g1_depth_preview/d435i_preview/'
ROOT = '/robonix/service/navigation/navigate'
STREAMS = {
    'core': {'/tf': TFMessage, '/tf_static': TFMessage, '/baselink2map': Odometry,
             '/localization_3d_confidence': Float32, '/cad_scan_fusion': LaserScan,
             '/cad_teb/display_path': Path, '/teb_check/poses': PoseArray,
             '/cad_teb/scan_stop': MarkerArray, CAM+'color/camera_info': CameraInfo},
    'camera': {CAM+'color/image_raw': Image, CAM+'aligned_depth_to_color/image_raw': Image},
    'cloud': {'/map': PointCloud2, '/map_2d': OccupancyGrid, '/cloud_registered_body_1': PointCloud2}
}
UP = {'/initialpose': PoseWithCovarianceStamped, '/cad_teb/region': PolygonStamped}
if sys.argv[1:] != ['camera']:
    if os.getenv('G1_LAPTOP'):
        UP.pop('/cad_teb/region')
    elif os.getenv('G1_ONBOARD_CHECK'):
        from geometry_msgs.msg import TransformStamped
        from map.msg import MapLifecycle
        STREAMS['core'].update({'/camera/extrinsics': TransformStamped,
                                '/cad_teb/lifecycle': MapLifecycle,
                                '/cad_teb/pose': PoseWithCovarianceStamped})
    from navigation.srv import Navigate, GetNavigationStatus, CancelNavigation
    SERVICES = {} if os.getenv('G1_LAPTOP') else {ROOT: Navigate, ROOT+'/status': GetNavigationStatus, ROOT+'/cancel': CancelNavigation}
HEADER = struct.Struct('!HI')
LATCH = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
STATIC = {'/camera/extrinsics', '/cad_teb/lifecycle', '/map', '/map_2d', '/tf_static'}


def send(stream, key, message):
    payload = serialize_message(message)
    name = key.encode()
    stream.write(HEADER.pack(len(name), len(payload)) + name + payload)
    stream.flush()


def receive(stream, dispatch):
    while True:
        header = stream.read(HEADER.size)
        if not header:
            return
        size, length = HEADER.unpack(header)
        if size > 256 or length > 256*1024*1024:
            raise ValueError('invalid relay frame')
        dispatch(stream.read(size).decode(), stream.read(length))


def board(group):
    # Keep ROS diagnostics off the binary channel.
    pipe = os.fdopen(os.dup(1), 'wb')
    os.dup2(2, 1)
    rclpy.init(args=[])
    node = rclpy.create_node('wifi_'+group)
    last = {}
    waiting = set()
    # Leave airtime for SDK feedback. The wired CAD input stays at 15 FPS.
    nx = bool(os.getenv('G1_NX_MODE'))
    period = (.48 if nx else .045) if group == 'camera' else (.9 if nx else .28)
    cv2.setNumThreads(1)

    def forward(key, msg):
        now = time.monotonic()
        if key in ('/map','/map_2d') and key in last:
            return
        if group == 'camera' or key == '/cloud_registered_body_1':
            if key in waiting or now-last.get(key,0) < period:
                return
            waiting.add(key)
        if key == '/cloud_registered_body_1' and msg.height == 1:
            points = np.frombuffer(msg.data, dtype=f'V{msg.point_step}')
            reduced = points[::max(1,(len(points)+1999)//2000)]
            msg.data = array.array('B', reduced.tobytes())
            msg.width = len(reduced)
            msg.row_step = msg.width * msg.point_step
        last[key] = now
        if group == 'camera':
            depth = msg.encoding in ('16UC1','mono16')
            if not depth and msg.encoding not in ('rgb8','bgr8'):
                return
            pixels = np.frombuffer(msg.data, np.uint16 if depth else np.uint8)
            shape = (msg.height,msg.width) if depth else (msg.height,msg.width,3)
            ext, params = ('.png',[cv2.IMWRITE_PNG_COMPRESSION,1]) if depth else ('.jpg',[cv2.IMWRITE_JPEG_QUALITY,85])
            ok, data = cv2.imencode(ext, pixels.reshape(shape), params)
            if not ok:
                return
            msg.data = array.array('B', data.tobytes())
        send(pipe, key, msg)

    for key, cls in STREAMS[group].items():
        node.create_subscription(cls, key, lambda m,k=key: forward(k,m),
                                 LATCH if key in STATIC else qos_profile_sensor_data)
    if group == 'core':
        pubs = {k:node.create_publisher(t,k,1) for k,t in UP.items()}
        clients = {k:node.create_client(t,k) for k,t in SERVICES.items()}

    def incoming(key, data):
        if key in STREAMS[group]:
            waiting.discard(key)
            return
        if group != 'core':
            raise ValueError('unexpected request')
        if key in UP:
            pubs[key].publish(deserialize_message(data, UP[key]))
            return
        name, ident = key.split('#')
        req = deserialize_message(data, SERVICES[name].Request)
        if name == ROOT:
            stamp = req.goal.header.stamp
            if abs(time.time()-stamp.sec-stamp.nanosec*1e-9) > 1:
                return
        future = clients[name].call_async(req)
        future.add_done_callback(lambda f: send(pipe, key, f.result()))

    def reader():
        try:
            with os.fdopen(os.dup(0), 'rb') as stream:
                receive(stream, incoming)
        finally:
            rclpy.try_shutdown()

    threading.Thread(target=reader,daemon=True).start()
    try:
        rclpy.spin(node)
    except rclpy.executors.ExternalShutdownException:
        pass


def laptop():
    rclpy.init()
    node = rclpy.create_node('cad_wifi_preview')
    children = {}
    readers = []
    pending = {}
    pubs = {}
    for group, topics in STREAMS.items():
        for key, cls in topics.items():
            name = '/teb_check/path' if key == '/cad_teb/display_path' else key
            pubs[key] = node.create_publisher(cls, name, LATCH if key in STATIC else 5)

    def incoming(key, data):
        if '#' in key:
            future = pending.get(key)
            if future is not None:
                future.set_result(data)
            return
        cls = next(t[key] for t in STREAMS.values() if key in t)
        msg = deserialize_message(data, cls)
        if cls == Image:
            pixels = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_UNCHANGED)
            if pixels is None or pixels.nbytes != msg.height*msg.step:
                return
            msg.data = array.array('B', pixels.tobytes())
        pubs[key].publish(msg)
        if cls == Image or key == '/cloud_registered_body_1':
            stream = children['camera' if cls == Image else 'cloud'].stdin
            stream.write(HEADER.pack(len(key),0)+key.encode())
            stream.flush()

    def reader(proc, group):
        try:
            receive(proc.stdout, incoming)
            print(group, "closed", proc.poll(), file=sys.stderr)
        finally:
            rclpy.try_shutdown()

    def call(name, req, reply):
        from concurrent.futures import Future, TimeoutError
        key = name+'#'+uuid.uuid4().hex
        f = pending[key] = Future()
        try:
            send(children['core'].stdin,key,req)
            return deserialize_message(f.result(timeout=.3 if name.endswith('/status') else 3), type(reply))
        except TimeoutError:
            reply.detail = 'wireless timeout'
            return reply
        finally:
            pending.pop(key,None)

    try:
        for group in STREAMS:
            flag = '-e G1_NX_MODE=1 ' if os.getenv('G1_NX_MODE') or os.getenv('G1_ONBOARD_CHECK') else ''
            if os.getenv('G1_LAPTOP'):
                flag += '-e G1_LAPTOP=1 '
            elif os.getenv('G1_ONBOARD_CHECK'):
                flag += '-e G1_ONBOARD_CHECK=1 '
            cmd = (f"docker exec -i {flag}g1_p0_retry bash -c 'source /ros2_integrated/scripts/env.sh >&2; "
                   "source /tmp/g1_idl/install/local_setup.bash >&2; export OPENBLAS_NUM_THREADS=1; "
                   f"exec python3 -u /tmp/wifi_relay.py {group}'")
            host = os.environ['RK_HOST']
            if group == 'camera':
                host = os.environ['NX_HOST']
                cmd = (f"docker exec -i {flag}g1_p0_depth bash -c 'source /opt/ros/humble/setup.bash >&2; "
                       "export OPENBLAS_NUM_THREADS=1; exec python3 -u /tmp/wifi_relay.py camera'")
            proc = children[group] = subprocess.Popen(
                ['ssh','-F',os.environ['G1_WIFI_SSH'],host,cmd],
                stdin=subprocess.PIPE,stdout=subprocess.PIPE)
            thread = threading.Thread(target=reader, args=(proc, group))
            readers.append(thread)
            thread.start()
        for key,cls in UP.items():
            node.create_subscription(cls,key,lambda m,k=key: send(children['core'].stdin,k,m),1)
        for key,cls in SERVICES.items():
            node.create_service(cls,key,lambda q,r,k=key: call(k,q,r))
        rclpy.spin(node)
    except rclpy.executors.ExternalShutdownException:
        pass
    finally:
        for proc in children.values():
            proc.stdin.close()
            proc.terminate()
            proc.wait()
        for thread in readers:
            thread.join()


if __name__ == '__main__':
    if len(sys.argv) == 2:
        board(sys.argv[1])
    else:
        laptop()
