"""Prepare the G1 planning-only deployment from live CAD and RealSense TF."""
from collections import deque
from pathlib import Path
from tempfile import NamedTemporaryFile
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformListener, TransformException
import yaml

from grid_plan import PLANNING_RADIUS_M

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'cad_teb/rbnx-build'
CAM = '/g1_depth_preview/d435i_preview'


def camera_mount():
    rclpy.init()
    node = rclpy.create_node('cad_boot_check')
    buf = Buffer()
    listener = TransformListener(buf, node)
    good = deque(maxlen=5)

    def confidence(msg):
        if .90 <= msg.data <= 1:
            good.append(time.monotonic())
        else:
            good.clear()

    node.create_subscription(Float32, '/localization_3d_confidence', confidence, qos_profile_sensor_data)
    needed = ['/map_2d', '/cad_scan_fusion', '/baselink2map', CAM+'/color/image_raw',
              CAM+'/aligned_depth_to_color/image_raw', CAM+'/color/camera_info']
    deadline = time.monotonic() + 600
    report = 0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.2)
        now = time.monotonic()
        if now < report:
            continue
        report = now + 2
        missing = [t for t in needed if node.count_publishers(t) != 1]
        if missing or len(good) < 5 or now-good[-5] > 2:
            print('Waiting for topics', missing, 'and stable localization', len(good), flush=True)
            continue
        optical = 'fusion_depth_optical_candidate'
        try:
            buf.lookup_transform('map', 'base_link', rclpy.time.Time())
            buf.lookup_transform('d435i_preview_link', 'd435i_preview_color_optical_frame',
                                 rclpy.time.Time())
            a = buf.lookup_transform('body', optical, rclpy.time.Time()).transform
            b = buf.lookup_transform('d435i_preview_depth_optical_frame', 'd435i_preview_link',
                                     rclpy.time.Time()).transform
        except TransformException as exc:
            print(exc, flush=True)
            continue
        # CAD's depth optical frame and the RealSense depth optical frame coincide.
        def transform(t):
            p, q = t.translation, t.rotation
            return np.array([p.x, p.y, p.z]), Rotation.from_quat([q.x, q.y, q.z, q.w])

        p, r = transform(a)
        x, s = transform(b)
        values = [*(p+r.apply(x)), *(r*s).as_euler('xyz')]
        node.destroy_node()
        rclpy.shutdown()
        return {'camera_mount_'+k: float(v) for k, v in zip(('x','y','z','roll','pitch','yaw'), values)}
    raise RuntimeError('CAD localization or camera unavailable')


def prepare(mount):
    manifest = yaml.safe_load((ROOT/'robonix_manifest.yaml').read_text())
    env = manifest['env']
    for key in ('G1_LIDAR_CPUSET', 'ROBONIX_SCENE_CPUSET', 'RBNX_BUILD_CACHE'):
        env.pop(key, None)
    env.update(G1_CAD_PREVIEW='1', ROBONIX_DEPLOY_DIR=str(ROOT), ROS_DOMAIN_ID='87', G1_ALLOW_MOTION='false',
               G1_ARM_ACTIONS_ENABLED='false', G1_ARM_ACTION_ACK='', SCENE_MAP_ID='5l_lab',
               SCENE_RESTORE_ANNOTATIONS='1', SCENE_REGION_CENTER_ONLY='1', SCENE_BASE_FRAME='base_link', ROBONIX_SCENE_WAIT_FOR_MAPPING='0',
               ROBONIX_CLIENT_SETTINGS=str(ROOT/'config/robonix_client_settings.yaml'),
               ROBONIX_PILOT_SOUL=str(ROOT/'config/pilot_soul.md'))
    # Docker mounts only SCENE_DATA_DIR at /data/robonix. Use the image's
    # in-container defaults for each store inside this map's own directory.
    env['SCENE_DATA_DIR'] = str(ROOT/'rbnx-build/data/scene/5l_lab')
    env['SCENE_ANNOTATIONS_DIR'] = '/data/robonix/cad_annotations'
    for key in ('SCENE_OBJECT_MEMORY_DB', 'SCENE_GRAPH_CACHE_DIR'):
        env.pop(key, None)
    for component in manifest['system'].values():
        if 'listen' in component:
            component['listen'] = '127.0.0.1:' + component['listen'].split(':')[-1]
    camera = next(p for p in manifest['primitive'] if p['name']=='realsense_camera')
    camera['config'].update(mount, external_topics=True, launch_realsense=False,
        publish_camera_mount_tf=True, camera_mount_parent_frame='body',
        camera_mount_child_frame='d435i_preview_link', extrinsics_base_frame='base_link',
        extrinsics_camera_frame='d435i_preview_color_optical_frame', rgb_topic=CAM+'/color/image_raw',
        depth_topic=CAM+'/aligned_depth_to_color/image_raw', intrinsics_topic=CAM+'/color/camera_info')
    manifest['primitive'] = [dict(name='robot_description', manifest='package_manifest.native.yaml',
        path=str(ROOT/'rbnx-boot/cache/primitive-robot-description-rbnx')), camera]
    scene = next(s for s in manifest['service'] if s['name']=='scene')
    scene['config']['web_host'] = '127.0.0.1'
    # In the 5l_lab PCD the floor is below the localization frame's origin.
    if env['SCENE_MAP_ID'] == '5l_lab':
        perception = scene['config'].setdefault('perception', {})
        perception.setdefault('dualmap', {})['floor_z_m'] = -1.24
    manifest['service'] = [dict(name=name, path=str(ROOT/'cad_teb'), config=dict(map_id='5l_lab'))
                           for name in ('mapping', 'cad_teb')] + [scene]
    manifest['skill'] = [dict(name='semantic_navigation', path=str(ROOT/'packages/semantic_navigation'),
        config=dict(landmarks_file='cad_teb/landmarks.yaml', expected_map_id='5l_lab',
                    require_verified=False, navigation_provider_id='cad_teb', mapping_provider_id='mapping',
                    scene_provider_id='scene'))]
    active = {p['name'] for group in ('primitive','service','skill') for p in manifest[group]}
    soma = yaml.safe_load((ROOT/'soma.yaml').read_text())
    # Scene tests cell squares, CAD uses obstacle centres plus half a cell diagonal.
    resolution = yaml.safe_load((ROOT/'pcb_map/grids_2d/5l_lab/map.yaml').read_text())['resolution']
    clearance = PLANNING_RADIUS_M + resolution * (np.sqrt(.5) - .5)
    angles = np.arange(16) * (-np.pi / 8)
    radius = clearance / np.cos(np.pi / 16)
    soma['robot']['footprint']['points'] = (radius * np.column_stack(
        (np.cos(angles), np.sin(angles)))).tolist()
    # CAD already owns base_link and livox_frame. Keep the model tree separate.
    urdf = (ROOT/soma['urdf']['path']).read_text().replace('/data/robonix/', str(ROOT.parents[1])+'/')
    for frame in ('base_link', 'livox_frame'):
        urdf = urdf.replace('"'+frame+'"', '"g1_'+frame+'"')
    (OUT/'g1.urdf').write_text(urdf)
    soma['urdf']['path'] = './g1.urdf'

    def filter_parts(part):
        for entry in part.get('exports', []):
            if entry['provider_id'] == 'nav2':
                entry['provider_id'] = 'cad_teb'
            if entry['provider_id'] == 'semantic_navigation':
                for cap in entry['capabilities']:
                    if cap['path'].endswith('/navigate_landmark'):
                        cap['description'] = (
                            'Preview a path with navigate_landmark(name). Pass the saved landmark, '
                            'Scene display name, object ID, unique label or region name/ID directly. No motion.')
        if 'exports' in part:
            part['exports'] = [e for e in part['exports'] if e['provider_id'] in active]
        if part.get('urdf_link') == 'base_link':
            part['urdf_link'] = 'g1_base_link'
        for values in part.values():
            if isinstance(values, list):
                for item in values:
                    if isinstance(item, dict):
                        filter_parts(item)

    filter_parts(soma['robot'])
    soma['description'] = dict(summary='G1 planning preview on 5l_lab',
        can_do=['Read RGB-D and map pose', 'Preview paths to coordinates, saved landmarks, Scene objects and regions'],
        cannot_do=['Move the chassis or arms'], notes=['Test landmark is unverified'])
    (OUT/'soma.yaml').write_text(yaml.safe_dump(soma, sort_keys=False).replace('Nav2','CAD + TEB').replace('RTAB-Map','5l_lab'))
    manifest['system']['soma']['robot_yaml'] = str(OUT/'soma.yaml')
    with NamedTemporaryFile(mode='w', dir=ROOT, delete=False) as output:
        yaml.safe_dump(manifest, output, sort_keys=False)
    Path(output.name).replace(ROOT/'.g1-boot-cad-teb.yaml')


if __name__ == '__main__':
    prepare(camera_mount())
