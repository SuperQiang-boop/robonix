"""Prepare the G1 deployment from live CAD and RealSense TF."""
from collections import deque
from pathlib import Path
from tempfile import NamedTemporaryFile
import time
import os
import secrets

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformListener, TransformException
import yaml

from grid_plan import Grid, PLANNING_RADIUS_M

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
            pose = buf.lookup_transform('map', 'base_link', rclpy.time.Time())
            buf.lookup_transform('d435i_preview_link', 'd435i_preview_color_optical_frame',
                                 rclpy.time.Time())
            a = buf.lookup_transform('body', optical, rclpy.time.Time()).transform
            b = buf.lookup_transform('d435i_preview_depth_optical_frame', 'd435i_preview_link',
                                     rclpy.time.Time()).transform
        except TransformException as exc:
            print(exc, flush=True)
            continue
        if os.getenv('G1_NX_CONFIRM') == 'AUTO':
            grid = Grid.load(ROOT/'pcb_map/grids_2d/5l_lab/map.yaml', PLANNING_RADIUS_M)
            position = pose.transform.translation
            xy = (position.x, position.y)
            if not grid.clear_segment(xy, xy):
                raise RuntimeError(f'G1 {xy} outside traversable area')
            print(f'G1 5l_lab {xy}', flush=True)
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
    originals = {p['name']: p for group in ('primitive', 'skill') for p in manifest[group]}
    env = manifest['env']
    if os.getenv('G1_WIFI_PROFILE'):
        env['FASTRTPS_DEFAULT_PROFILES_FILE'] = os.environ['G1_WIFI_PROFILE']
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
    nx = os.getenv('G1_NX_MODE')
    laptop = os.getenv('G1_LAPTOP') == '1'
    onboard = os.getenv('G1_ONBOARD_CHECK') == '1' and not laptop
    if onboard and nx:
        raise ValueError('onboard verification cannot use the laptop control link')
    live = nx == 'manual'
    if onboard:
        chassis, arm = originals['g1_chassis'], originals['g1_arm']
        chassis['config'].update(network_interface='eth0', allow_motion=False,
            twist_in_topic='/g1_standby/disabled', odom_topic='/g1_standby/odom',
            publish_odom_tf=False, max_linear_x_mps=.25, max_linear_y_mps=.15, max_angular_z_rps=.30)
        arm['config'].update(network_interface='eth0', allow_actions=False, action_ack='')
        manifest['primitive'].extend([chassis, arm])
    if nx:
        if nx not in ('check', 'manual') or not os.getenv('G1_WIFI_PROFILE'):
            raise ValueError('NX requires a wireless deployment')
        for key in ('G1_IPC_SOCKET', 'NX_HOST', 'G1_WIFI_SSH', 'G1_NX_MODE'):
            env[key] = os.environ[key]
        env.update(G1_NETWORK_INTERFACE='eth0', G1_ALLOW_MOTION=str(live).lower(),
                   G1_ARM_ACTIONS_ENABLED=str(live).lower(),
                   G1_ARM_ACTION_ACK='G1_ARM_ACTIONS_APPROVED' if live else '')
        # Isolate each boot from old publishers on this laptop.
        session = Path(env['G1_IPC_SOCKET']).parent.name.split('.')[-1]
        topic = f'/g1_manual/session_{session}/limited_twist'
        chassis, arm = originals['g1_chassis'], originals['g1_arm']
        chassis['config'].update(nx_link=True, network_interface='eth0', allow_motion=live,
            twist_in_topic=topic, odom_topic='/g1_standby/odom', publish_odom_tf=False,
            max_linear_x_mps=.25, max_linear_y_mps=.15, max_angular_z_rps=.30)
        arm['config'].update(nx_link=True, network_interface='eth0', allow_actions=live,
                             action_ack=env['G1_ARM_ACTION_ACK'])
        manifest['primitive'].extend([chassis, arm])
        if live:
            manifest['skill'].extend([originals['g1_arm_actions'], dict(name='g1_basic_movement',
                path=str(ROOT/'packages/g1_basic_movement'), config=dict(twist_in_topic=topic))])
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
            if entry['provider_id'] == 'g1_chassis':
                for cap in entry['capabilities']:
                    if cap['path'].endswith('/twist_in'):
                        cap['description'] = 'Explicit manual input only' if live else 'Disabled'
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
    if live:
        soma['description']['can_do'].append('Short manual moves and arm presets only on explicit request')
        soma['description']['cannot_do'] = ['Autonomous navigation, chained or repeated commands']
        exports = soma['robot']['exports']
        exports[:] = [e for e in exports if e['provider_id'] != 'g1_basic_movement']
        exports.append(dict(provider_id='g1_arm', capabilities=[
            dict(path='robonix/primitive/arm/action', description='Manual arm preset')]))
        for name, tools in [('g1_basic_movement', ['move', 'stop']), ('g1_arm_actions', ['run'])]:
            if not any(e['provider_id'] == name for e in exports):
                exports.append(dict(provider_id=name, capabilities=[
                    dict(path=f'robonix/skill/{name}/{tool}', description=tool+' on explicit request')
                    for tool in tools]))
    (OUT/'soma.yaml').write_text(yaml.safe_dump(soma, sort_keys=False).replace('Nav2','CAD + TEB').replace('RTAB-Map','5l_lab'))
    manifest['system']['soma']['robot_yaml'] = str(OUT/'soma.yaml')
    if laptop or onboard:
        (OUT/'nx.xml').write_text((Path(__file__).parent/'wired.xml').read_text().replace(
            '192.168.123.200', '192.168.123.164'))
    if laptop:
        env['G1_LAPTOP'] = '1'
        if os.getenv('G1_NX_CONFIRM') == 'AUTO':
            token = secrets.token_hex(24)
            manifest['service'][1]['config']['semantic_token'] = token
            manifest['skill'][0]['config']['semantic_token'] = token
            describe_navigation()
    if onboard:
        split_onboard(manifest)
        return
    with NamedTemporaryFile(mode='w', dir=ROOT, delete=False) as output:
        yaml.safe_dump(manifest, output, sort_keys=False)
    Path(output.name).replace(ROOT/('.g1-boot-cad-nx.yaml' if nx else '.g1-boot-cad-teb.yaml'))


def describe_navigation():
    soma = yaml.safe_load((OUT/'soma.yaml').read_text())
    soma['description'] = dict(summary='G1 low-speed semantic navigation on 5l_lab',
        can_do=['Navigate once on explicit request'], cannot_do=['Move arms or retry automatically'])
    for entry in soma['robot']['exports']:
        if entry['provider_id'] == 'semantic_navigation':
            for cap in entry['capabilities']:
                if cap['path'].endswith('/navigate_landmark'):
                    cap['description'] = 'Real movement to a named target on explicit request only. Never retry.'
    (OUT/'soma.yaml').write_text(yaml.safe_dump(soma, sort_keys=False))


def split_onboard(manifest):
    # Scene shares the NX Atlas through SSH. Both sides bind only to loopback.
    laptop = dict(manifest, system={}, primitive=[], skill=[], service=[manifest['service'][-1]])
    (OUT/'scene.yaml').write_text(yaml.safe_dump(laptop, sort_keys=False))
    manifest['service'] = manifest['service'][:-1]
    base = '/work/src/examples/robot-unitree-g1'
    for group in ('primitive', 'service', 'skill'):
        for entry in manifest[group]:
            entry['path'] = entry['path'].replace(str(ROOT), base).replace('${ROBONIX_DEPLOY_DIR}', base)
    manifest['system']['soma']['robot_yaml'] = base + '/cad_teb/rbnx-build/soma.yaml'
    manifest['env'] = dict(
        ROBONIX_DEPLOY_DIR=base, ROBONIX_SOURCE_PATH='/work/src',
        ROBONIX_PROVIDER_BIND_HOST='127.0.0.1', ROBONIX_ADVERTISE_HOST='127.0.0.1',
        ROBONIX_PILOT_SOUL=base+'/config/pilot_soul.md',
        G1_CAD_PREVIEW='1', G1_MAP_ID='5l_lab', ROS_DOMAIN_ID='87',
        G1_ONBOARD_CHECK='1', G1_ALLOW_MOTION='false', G1_ARM_ACTIONS_ENABLED='false',
        G1_ARM_ACTION_ACK='', G1_NETWORK_INTERFACE='eth0', G1_IPC_SOCKET='/tmp/g1-core/sdk.sock',
        RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
        FASTRTPS_DEFAULT_PROFILES_FILE=base+'/cad_teb/rbnx-build/nx.xml')
    if os.getenv('G1_NX_CONFIRM') == 'AUTO':
        token = secrets.token_hex(24)
        topic = '/g1_manual/session_' + secrets.token_hex(12) + '/limited_twist'
        manifest['env'].update(G1_ONBOARD_CHECK='0', G1_ALLOW_MOTION='true',
                               G1_CAD_PREVIEW='0', G1_NAV_TOPIC=topic)
        chassis = next(p for p in manifest['primitive'] if p['name'] == 'g1_chassis')
        chassis['config'].update(allow_motion=True, twist_in_topic=topic)
        manifest['service'][1]['config'].update(stop_pulse='/tmp/g1-navigation.pulse', semantic_token=token)
        manifest['skill'][0]['config']['semantic_token'] = token
        describe_navigation()
    # Offline Pilot starts without reading credentials or calling a model.
    manifest['system']['pilot']['vlm'] = dict(upstream='http://127.0.0.1:1/v1',
        api_key='offline', model='offline', api_format='openai')
    (OUT/'core.yaml').write_text(yaml.safe_dump(manifest, sort_keys=False))
    urdf = OUT/'g1.urdf'
    urdf.write_text(urdf.read_text().replace(str(ROOT.parents[1])+'/', '/work/src/'))


if __name__ == '__main__':
    prepare(camera_mount())
