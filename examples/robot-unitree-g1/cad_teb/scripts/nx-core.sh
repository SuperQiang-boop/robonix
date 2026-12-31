#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../.."
log=${1:?log directory}
export G1_ONBOARD_CHECK=1 G1_CAD_PREVIEW=1 ROBONIX_ATLAS=127.0.0.1:50051
export PATH=/usr/bin:$HOME/.cargo/bin:$HOME/.local/bin:$PATH
export ROBONIX_DEPLOY_DIR=$PWD ROBONIX_SOURCE_PATH=$(realpath ../..)
if [[ -f env.sh ]]; then source env.sh; fi
export G1_ALLOW_MOTION=false G1_ARM_ACTIONS_ENABLED=false G1_ARM_ACTION_ACK='' G1_MAP_ID=5l_lab
export NO_PROXY='*' no_proxy='*' ROS_DOMAIN_ID=87 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
source cad_teb/scripts/wifi.sh
source /opt/ros/humble/setup.bash
tmp=$(mktemp -d /tmp/g1-ssh.XXXXXXXX)
export NX_CONTROL=$tmp/ssh
remote=(ssh -F "$G1_WIFI_SSH" -S "$NX_CONTROL")
root=.local/share/robonix-g1/core/src/examples/robot-unitree-g1
owner=${G1_SESSION:?}
[[ $owner =~ ^[0-9a-f]{32}$ ]] || exit 2
stop_owned="id=\$(docker ps -q --filter name=^/g1-robonix-core$ --filter label=g1.session=$owner); if test -n \"\$id\"; then docker stop -t 10 \"\$id\"; fi"
cleanup() {
    if [[ -n ${panel:-} ]]; then kill "$panel" 2>/dev/null || true; wait "$panel" || true; fi
    if [[ -n ${client:-} ]]; then kill "$client" 2>/dev/null || true; wait "$client" || true; fi
    if [[ -n ${scene:-} ]]; then kill -INT "$scene" 2>/dev/null || true; wait "$scene" || true; fi
    "${remote[@]}" "$NX_HOST" "$stop_owned" || true
    if [[ -n ${core:-} ]]; then wait "$core" || true; fi
    "${remote[@]}" -O exit "$NX_HOST" || true
    rmdir "$tmp" || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
nxlog=$log/nx.log
start_proxy() {
    "${remote[@]}" "$NX_HOST" "$stop_owned" || return 1
    port=50051
    files=(nx.xml core.yaml soma.yaml g1.urdf)
    copy='cp cad_teb/rbnx-build/core.yaml .'
    if [[ ${G1_LAPTOP:-} == 1 ]]; then
        port=50189
        files=(nx.xml)
        if [[ ${G1_NX_CONFIRM:-} == AUTO ]]; then
            tar czf - cad_teb/control/{nx_navigation,drive,steering,nx_guard}.py |
                "${remote[@]}" "$NX_HOST" "cd ~/.local/share/robonix-g1/core && flock -n ../control.lock tar xzf - -C src/examples/robot-unitree-g1" || return 1
        fi
        copy=:
    fi
    "${remote[@]}" -o ExitOnForwardFailure=yes -M -fN -L "127.0.0.1:$port:127.0.0.1:$port" "$NX_HOST" || return 1
    tar -C cad_teb/rbnx-build -czf - "${files[@]}" |
        "${remote[@]}" "$NX_HOST" "set -e; cd $root; ! docker inspect g1-robonix-core >/dev/null 2>&1 || exit 1; tar xzf - -C cad_teb/rbnx-build; $copy" || return 1
    token=
    if [[ ${G1_LAPTOP:-} == 1 && ${G1_NX_CONFIRM:-} == AUTO ]]; then
        token=$(/usr/bin/python3 -c 'import yaml; print(yaml.safe_load(open(".g1-boot-cad-teb.yaml"))["service"][1]["config"]["semantic_token"])') || return 1
    fi
    "${remote[@]}" "$NX_HOST" 'cd ~/.local/share/robonix-g1/core && exec bash src/examples/robot-unitree-g1/cad_teb/scripts/nx-run.sh' "$owner" "${G1_NX_CONFIRM:-check}" "${G1_LAPTOP:-0}" <<<"$token" >"$nxlog" 2>&1 &
    core=$!
}
start_proxy
wait_up() {
    echo "正在启动 $3，日志见 $2"
    for i in {1..240}; do
        if ! kill -0 "$1" 2>/dev/null; then
            echo "启动进程已退出，日志见 $2" >&2
            if [[ $2 == "$log/nx.log" ]]; then tr '\r' '\n' <"$2" | tail -n 12 >&2; fi
            return 1
        fi
        grep -Fqs "${4:-component(s) up}"  "$2" && return
        if (( i % 15 == 0 )); then
            echo "$3 已等待 ${i} 秒"
            if [[ $1 == "$core" ]] && grep -qs ':: skill ::' "$2"; then
                "${remote[@]}" "$NX_HOST" "cd $root && if test rbnx-boot/logs/semantic_navigation.log -nt core.yaml; then tail -n 10 rbnx-boot/logs/semantic_navigation.log; fi" >"$log/semantic-start.log" || return 1
                if grep -q 'semantic_navigation: process exited with exit status' "$log/semantic-start.log"; then
                    echo "语义导航启动失败，日志见 $log/semantic-start.log" >&2
                    tail -n 2 "$log/semantic-start.log" >&2
                    return 1
                fi
            fi
        fi
        sleep 1
    done
    echo "$3 启动超时，日志见 $2" >&2
    return 1
}
if [[ ${G1_LAPTOP:-} == 1 ]]; then
    wait_up "$core" "$log/nx.log" "NX 导航代理" "NX navigation ready"
    env --default-signal=INT rbnx boot --no-update-check -f "$PWD/.g1-boot-cad-teb.yaml" >"$log/laptop.log" 2>&1 &
    scene=$!
    wait_up "$scene" "$log/laptop.log" "笔记本 Robonix"
    bash cad_teb/scripts/activate.sh semantic_navigation >"$log/semantic.log" 2>&1
    (source cad_teb/scripts/env.sh; /usr/bin/python3 verify.py pose)
    if ! ss -H -ltn 'sport = :7860' | grep -q .; then
        ui=$HOME/robonix-client/.venv/bin/robonix-client
        [[ -x $ui ]] || { echo "未安装客户端 $ui"; exit 1; }
        env -u VLM_API_KEY -u PYTHONPATH "$ui" --robot-host 127.0.0.1 --atlas-port 50051 >"$log/client.log" 2>&1 &
        client=$!
    fi
    /usr/bin/python3 - <<'CHECK'
import json, time, urllib.request
for _ in range(20):
    try:
        with urllib.request.urlopen('http://127.0.0.1:7860/api/system?atlas=127.0.0.1:50051', timeout=2) as response:
            if json.load(response)['summary']['state'] == 'ready':
                print('Robonix Client http://127.0.0.1:7860/')
                break
    except (OSError, ValueError, KeyError):
        pass
    time.sleep(.5)
else:
    raise SystemExit('客户端无法连接本机 Atlas，请检查 7860 端口和 client.log')
CHECK
else
    wait_up "$core" "$log/nx.log" "NX 核心服务和语义导航"
    "${remote[@]}" "$NX_HOST" 'docker exec g1-robonix-core bash cad_teb/scripts/activate.sh semantic_navigation' >"$log/semantic.log" 2>&1
    (source cad_teb/scripts/env.sh; /usr/bin/python3 nx_forward.py core)
    env --default-signal=INT rbnx boot --skip-system --no-update-check -f "$PWD/cad_teb/rbnx-build/scene.yaml" --log-dir "$log/scene" >"$log/laptop.log" 2>&1 &
    scene=$!
    wait_up "$scene" "$log/laptop.log" "笔记本 Scene"
    (source cad_teb/scripts/env.sh; /usr/bin/python3 nx_forward.py scene; /usr/bin/python3 verify.py pose)
fi
if [[ ${G1_NX_CONFIRM:-} == AUTO ]]; then
    if [[ ${G1_LAPTOP:-} == 1 ]]; then
        source cad_teb/scripts/nx-motion.sh
        exit
    fi
    (source cad_teb/scripts/env.sh; exec /usr/bin/python3 -u control/nx_guard.py) >"$log/navigation.log" 2>&1 &
    panel=$!
    echo 'Robonix + NX · 等待 STOP 窗口心跳，实机底盘模式'
else
    if [[ ${G1_LAPTOP:-} == 1 ]]; then echo 'Robonix + NX ready (read-only)'
    else echo 'NX + Scene ready (read-only)'; fi
fi
touch "$log/ready"
wait -n "$core" "$scene" ${panel:+"$panel"}
