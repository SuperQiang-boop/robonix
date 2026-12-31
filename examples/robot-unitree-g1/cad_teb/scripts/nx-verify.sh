#!/bin/bash
# Read-only checks. Do not submit any navigation, chassis or arm commands.
set -eo pipefail
cd "$(dirname "$0")/../.."
source cad_teb/scripts/wifi.sh
ssh -F "$G1_WIFI_SSH" "$NX_HOST" 'docker exec -i g1-robonix-core bash -c "export ROBONIX_ATLAS=127.0.0.1:50051 FASTRTPS_DEFAULT_PROFILES_FILE=\$PWD/cad_teb/rbnx-build/nx.xml; source cad_teb/scripts/env.sh; export PYTHONPATH=\$PWD/../packages/semantic_navigation:\$PYTHONPATH; exec python3 -"' <<'PY'
import asyncio
from pathlib import Path
import time
import rclpy
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32
from rclpy.qos import qos_profile_sensor_data
from semantic_navigation.core import LandmarkStore
from semantic_navigation.scene_targets import resolve_target, _scene_call
from verify import ATLAS

states = {p.id: p.state.name for p in ATLAS.query(raise_on_error=True)}
print(states)
for name in ('soma', 'executor', 'pilot', 'liaison', 'chronos', 'mapping', 'cad_teb',
             'semantic_navigation', 'scene', 'g1_arm', 'g1_chassis', 'realsense_camera', 'robot_description'):
    if states.get(name) != 'ACTIVE':
        raise RuntimeError(name + ' not active')
if {'g1_arm_actions', 'g1_basic_movement', 'nav2'} & states.keys():
    raise RuntimeError('unexpected motion provider')
cmds = []
for path in Path('/proc').glob('[0-9]*/cmdline'):
    try:
        cmds.append(path.read_bytes().split(b'\0'))
    except FileNotFoundError:
        pass
daemons = [c for c in cmds if c[0].endswith(b'/g1_loco_daemon')]
if len(daemons) != 1 or b'--allow-motion' in daemons[0] or any(c[0].endswith(b'g1_arm_action_cli') for c in cmds):
    raise RuntimeError('unexpected SDK state')
rclpy.init()
n = rclpy.create_node('nx_read_check')
times, quality = [], []
n.create_subscription(Odometry, '/g1_standby/odom', lambda m: times.append(time.monotonic()), qos_profile_sensor_data)
n.create_subscription(Float32, '/localization_3d_confidence', lambda m: quality.append(m.data), qos_profile_sensor_data)
end = time.monotonic() + 10
while time.monotonic() < end:
    rclpy.spin_once(n, timeout_sec=.1)
if not times or time.monotonic()-times[-1] > .15 or not quality or quality[-1] < .9:
    raise RuntimeError('missing or stale robot feedback')
if n.count_publishers('/g1_standby/disabled') or n.count_subscribers('/cmd_vel'):
    raise RuntimeError('unexpected motion channel')
print('odom samples', len(times), 'max gap', max(b-a for a,b in zip(times,times[1:])), 'confidence', quality[-1])
n.destroy_node()
rclpy.shutdown()
store = LandmarkStore.from_path('landmarks.yaml')
async def check():
    regions = await _scene_call('scene', 'list_regions', {})
    print('regions', [r['name'] for r in regions['regions']])
    for name in ['栅格测试点'] + [r['name'] for r in regions['regions'] if not r['stale']][:1]:
        target = await resolve_target(store, name, store.map_id, store.map_generation, False, 'scene', 15)
        print(target.name, target.map_id, target.x, target.y)
asyncio.run(asyncio.wait_for(check(), 35))
PY
