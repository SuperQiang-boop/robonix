#!/bin/bash
# Never fall through to the legacy deployment on an error.
set -eo pipefail
cd "$(dirname "$0")/../.."
profile=MANUAL
planner=live
if [[ ${1:-} == --auto ]]; then
    profile=AUTO
    planner=auto
    echo '实机语义导航将直接驱动底盘，无需 HOLD。自主前进上限 0.50 m/s，横移 0.30 m/s，原地转向 0.60 rad/s。请保留独立急停，确认测试路线安全。'
    shift
fi
case "${1:-}" in
    '') reuse=false ;;
    --reuse-sensors) reuse=true ;;
    *) echo 'Usage: bash cad_teb/scripts/manual.sh [--auto] [--reuse-sensors]'; exit 2 ;;
esac
[[ $# -le 1 ]] || exit 2
echo '将启用 G1 真实低速控制及手臂预设。直接移动不经过路径规划。请确认急停在手、机器人站稳且周围已清空。'
read -r -p "确认后输入 $profile 继续：" answer
[[ "$answer" == "$profile" ]] || exit 1
umask 077
export ROBONIX_DEPLOY_DIR=$PWD ROBONIX_SOURCE_PATH=$(realpath ../..)
export PATH=/usr/bin:$HOME/.cargo/bin:$HOME/.local/bin:$PATH
if [[ -f env.sh ]]; then source env.sh; fi
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=0 ROBONIX_ATLAS=127.0.0.1:50051
unset G1_ALLOW_MOTION G1_ARM_ACTIONS_ENABLED G1_ARM_ACTION_ACK
export G1_MAP_ID=5l_lab RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export NO_PROXY="127.0.0.1,localhost,${NO_PROXY:-}" no_proxy="127.0.0.1,localhost,${no_proxy:-}"
source /opt/ros/humble/setup.bash
mkdir -p cad_teb/rbnx-build
exec 9>cad_teb/rbnx-build/boot.lock
flock -n 9 || { echo 'CAD boot already running'; exit 1; }
log=$PWD/logs/unified-$(date +%Y%m%d-%H%M%S)
mkdir -p "$log"
echo "Logs: $log"
if [[ ! -f cad_teb/rbnx-build/.rbnx-built ]]; then rbnx build --no-update-check -p cad_teb; fi
if ss -H -ltn 'sport = :50051' | grep -q .; then
    echo "Atlas port 50051 is already in use. Check rbnx inspect before restarting." >&2
    exit 1
fi
if ! $reuse; then
    G1_PREVIEW_LOG="$log" bash cad_teb/scripts/sensors.sh 9>&- &
    sensors=$!
    for i in {1..100}; do
        if ! kill -0 "$sensors" 2>/dev/null; then
            echo "Sensor startup failed. Logs: $log" >&2
            exit 1
        fi
        grep -qs '^STAGE .* localization' "$log/restart-nodes.log" && break
        sleep 1
    done
    grep -q '^STAGE .* localization' "$log/restart-nodes.log"
    bash cad_teb/scripts/board.sh "$planner" >"$log/board.log" 2>&1 9>&- &
    board=$!
fi
export G1_CAD_PREVIEW=1
if [[ -n "$DISPLAY" ]] && ! pgrep -fx "rviz2 -d $PWD/cad_teb/preview.rviz" >/dev/null; then
    bash cad_teb/scripts/rviz.sh >"$log/rviz.log" 2>&1 9>&- &
fi
echo 'Waiting for 5l_lab. Confirm localization with RViz 2D Pose Estimate.'
/usr/bin/python3 cad_teb/deployment.py
if ! $reuse; then kill -0 "$board" "$sensors"; fi
! pgrep -x g1_loco_daemon >/dev/null || exit 1
if ss -H -ltn 'sport = :50051' | grep -q .; then exit 1; fi
/usr/bin/python3 - "$profile" "$log/pulse" <<'PY'
import time,yaml,rclpy,sys,secrets
if not __debug__: raise RuntimeError("Python assertions required")
from pathlib import Path
from std_msgs.msg import Float32
from rclpy.qos import qos_profile_sensor_data
p=Path('.g1-boot-cad-teb.yaml')
assert 0<=time.time()-p.stat().st_mtime<600
d=yaml.safe_load(p.read_text()); orig=yaml.safe_load(Path('robonix_manifest.yaml').read_text())
assert [a['name'] for a in d['service']]==['mapping','cad_teb','scene']
assert [a['name'] for a in d['primitive']]==['robot_description','realsense_camera']
assert [a['name'] for a in d['skill']]==['semantic_navigation']
for group,name in [('primitive','g1_chassis'),('primitive','g1_arm'),('skill','g1_arm_actions')]:
 entry=next(a for a in orig[group] if a['name']==name)
 if name=='g1_chassis':
  entry['config'].update(twist_in_topic='/g1_standby/cmd_vel',odom_topic='/g1_standby/odom',max_linear_x_mps=0.,max_linear_y_mps=0.,max_angular_z_rps=0.,publish_odom_tf=False,allow_motion=True)
 if name=='g1_arm':
  entry['config'].update(allow_actions=True,action_ack=orig['env']['G1_ARM_ACTION_ACK'])
 d[group].append(entry)
for k in ('G1_ALLOW_MOTION','G1_ARM_ACTIONS_ENABLED','G1_ARM_ACTION_ACK'):
 d['env'][k]=orig['env'][k]
assert d['env']['G1_NETWORK_INTERFACE']=='enp7s0'
s=yaml.safe_load(Path(d['system']['soma']['robot_yaml']).read_text())
base=s['robot']['components'][0]
base['exports']=[yaml.safe_load(Path('soma.yaml').read_text())['robot']['components'][0]['exports'][0]]
s['robot']['exports'].append(dict(provider_id='g1_arm',capabilities=[dict(path='robonix/primitive/arm/action',description='G1 arm preset service on standby.')]))
rclpy.init();n=rclpy.create_node('standby_readback');quality=[]
n.create_subscription(Float32,'/localization_3d_confidence',lambda m:quality.append(m.data),qos_profile_sensor_data)
end=time.time()+4
while time.time()<end:
 rclpy.spin_once(n,timeout_sec=.15)
 for t in ['/g1_manual/limited_twist','/cmd_vel','/g1_standby/cmd_vel','/g1_standby/odom']:
  if n.count_publishers(t):raise RuntimeError(t)
assert n.count_subscribers('/g1_manual/limited_twist') == 0
print('quality',quality[-5:])
assert len(quality)>=5 and min(quality[-5:])>.9
assert [x.node_name for x in n.get_subscriptions_info_by_topic('/teb_check/cmd_vel')]==['cad_teb_preview']
n.destroy_node();rclpy.shutdown()
m=d
topic='/g1_manual/limited_twist'
m['primitive'][2]['config'].update(twist_in_topic=topic,max_linear_x_mps=.25,max_linear_y_mps=.15,max_angular_z_rps=.30)
m['skill'].append(dict(name='g1_basic_movement',path=str(Path('packages/g1_basic_movement').resolve()),config=dict(twist_in_topic=topic)))
s['robot']['components'][0]['exports'][0]['capabilities'][1]['description']='Dedicated low speed input for explicit operator commands only.'
s['description']=dict(summary='G1 operator-controlled arm presets and bounded direct movement. Landmark navigation preview only.',can_do=['On explicit user request use g1_arm_actions for a named arm preset','Use g1_basic_movement for explicit short operator commands only. Maximum 0.25 m/s, lateral 0.15 m/s, yaw 0.30 rad/s, 0.1 to 1 second.', 'Preview landmark, object and region routes with semantic_navigation'],cannot_do=['Execute autonomous landmark navigation or control individual fingers'],notes=['Never substitute direct motion for navigation, chain movement calls or replay previous requests.'])
for p,tools in [('g1_basic_movement',['move','stop']),('g1_arm_actions',['run'])]:
 s['robot']['exports'].append(dict(provider_id=p,capabilities=[dict(path='robonix/skill/'+p+'/'+t,description=t+' on explicit operator request') for t in tools]))
if sys.argv[1]=='AUTO':
    from cad_teb.control.steering import AUTO_LINEAR, AUTO_LATERAL, AUTO_PIVOT
    m['primitive'][2]['config'].update(max_linear_x_mps=AUTO_LINEAR,
        max_linear_y_mps=AUTO_LATERAL, max_angular_z_rps=AUTO_PIVOT)
    token=secrets.token_hex(24)
    m['service'][1]['config'].update(stop_pulse=sys.argv[2],semantic_token=token)
    m['skill'][0]['config']['semantic_token']=token
    m['skill'][-1]['config']['twist_in_topic']='/g1_manual/request'
    for entry in s['robot']['exports']:
        if entry['provider_id']=='semantic_navigation':
            entry['capabilities'][0]['description']='Real G1 navigation. Only on a fresh explicit navigation request, call navigate_landmark once with the requested landmark, Scene object or region name/ID. Never retry automatically.'
    s['description']['summary']='Real low-speed G1 semantic navigation, manual movement and arm presets.'
    s['description']['can_do'][-1]='Navigate to a landmark, visible object or named region using semantic_navigation. Cancel or stop on request.'
    s['description']['cannot_do']=['Control individual fingers','Replay or retry movements or navigate as a preview']
sp=Path('cad_teb/rbnx-build/manual-soma.yaml').resolve()
sp.write_text(yaml.safe_dump(s,sort_keys=False))
m['system']['soma']['robot_yaml']=str(sp)
Path('.g1-boot-cad-manual.yaml').write_text(yaml.safe_dump(m,sort_keys=False))
PY
if [[ $profile == AUTO ]]; then
    /usr/bin/python3 cad_teb/stop_panel.py "$log/pulse" 9>&- &
    panel=$!
    for i in {1..50}; do [[ -f "$log/pulse" ]] && break; sleep .1; done
    [[ -f "$log/pulse" ]] || exit 1
fi
env --default-signal=INT rbnx boot --no-update-check -f "$PWD/.g1-boot-cad-manual.yaml" 9>&- > >(tee "$log/manual.log") 2>&1 &
boot=$!
stop_boot() {
    if [[ -n ${panel:-} ]]; then kill -TERM "$panel" 2>/dev/null || true; fi
    if kill -0 "$boot" 2>/dev/null; then
        kill -INT "$boot"
        wait "$boot" || true
    fi
}
trap stop_boot EXIT
trap 'exit 130' INT TERM
for i in {1..240}; do
    kill -0 "$boot" || exit 1
    if grep -qs 'component(s) up' "$log/manual.log"; then break; fi
    sleep 1
done
grep -q 'component(s) up' "$log/manual.log"
(
cd cad_teb; export ROBONIX_ATLAS=127.0.0.1:50051 ROS_DOMAIN_ID=87 PATH=/usr/bin:$HOME/.cargo/bin:$HOME/.local/bin:$PATH; source scripts/env.sh; export NO_PROXY='*' no_proxy='*'
for p in semantic_navigation g1_arm_actions g1_basic_movement;do
PYTHONPATH="$PWD/../packages/$p/rbnx-build/codegen/proto_gen:$PYTHONPATH" /usr/bin/python3 - "$p" <<'PY'
import sys,asyncio,lifecycle_pb2
from verify import call,ATLAS,Transport
from mcp import ClientSession
from mcp.client.streamable_http import streamablehttp_client
p=sys.argv[1]
ns='robonix/skill/'+p+'/'
states={v.id:v.state.name for v in ATLAS.query(raise_on_error=True)}
print(p,states[p])
if states[p]=='INACTIVE':
 r=call(p,ns+'driver','Driver',lifecycle_pb2.Driver_Request(command=1,config_json='{}'))
 assert r.ok
assert ATLAS.query(id=p,raise_on_error=True)[0].state.name == 'ACTIVE'
async def check():
 with ATLAS.connect_capability(consumer_id='cad_teb_check',provider_id=p,contract_id=ns+({'g1_arm_actions':'run','semantic_navigation':'navigate_landmark','g1_basic_movement':'move'}[p]),transport=Transport.MCP) as ch:
  async with streamablehttp_client(ch.endpoint) as (rd,wr,_):
   async with ClientSession(rd,wr) as client:
    await client.initialize()
    print([(t.name,t.inputSchema.get('required')) for t in (await client.list_tools()).tools])
asyncio.run(check())
PY
done
/usr/bin/python3 -c "from verify import ATLAS;print({p.id:p.state.name for p in ATLAS.query() if p.id in ['semantic_navigation','g1_arm_actions','cad_teb','g1_chassis','g1_arm','g1_basic_movement']})"
)
if $reuse; then wait "$boot"; else wait -n "$boot" "$board" "$sensors"; fi
