# Sourced after local services are ready. Only a new operator confirmation may
# create another heartbeat stream. The desktop stays online while locked.
motion_log() {
    echo "$(date -Is) $*" | tee -a "$log/navigation.log"
}

check_motion_inputs() {
    [[ -f $G1_RELAY_MARKER ]] || return 1
    [[ $(ssh -F "$G1_WIFI_SSH" "$RK_HOST" docker exec g1_p0_retry cat /tmp/g1-planner-mode) == 1 ]] || return 1
    (source cad_teb/scripts/env.sh; timeout 15 /usr/bin/python3 -u -c 'from deployment import camera_mount; camera_mount()') || return 1
    [[ -f $G1_RELAY_MARKER ]]
}

restore_proxy() {
    if [[ -n $core ]] && grep -Fqs "NX navigation ready" "$nxlog" && kill -0 "$core" 2>/dev/null &&
       "${remote[@]}" -O check "$NX_HOST" 2>/dev/null; then
        return 0
    fi
    "${remote[@]}" -O exit "$NX_HOST" 2>/dev/null || true
    core=
    nxlog=$log/nx-$(date +%H%M%S).log
    start_proxy || return 1
    wait_up "$core" "$nxlog" "NX 导航代理" "NX navigation ready" || return 1
}

touch "$log/ready"
first=true
while kill -0 "$scene" 2>/dev/null; do
    if ! $first; then
        motion_log '运控已锁定，Robonix 保持运行。未确认实机静止前请使用独立急停。'
        # Discard keystrokes from before the lock and let outstanding dispatches expire.
        sleep 6
        /usr/bin/python3 -c 'import termios; termios.tcflush(0, termios.TCIFLUSH)' </dev/tty
        read -r -p '确认已静止、定位对齐、路线清空、独立急停在手，重新接通请输入 AUTO，退出按 Ctrl+C ' answer </dev/tty
        [[ $answer == AUTO ]] || continue
        if [[ -s $log/current-relay ]]; then
            export G1_RELAY_MARKER="$log/relay-$(cat "$log/current-relay")"
        fi
    fi
    first=false
    if ! check_motion_inputs; then
        motion_log '定位、地图、传感器或 RK 规划检查失败。若板端重启，请结束本次启动并重新加载感知。'
        continue
    fi
    if ! restore_proxy; then
        motion_log 'NX 代理连接失败，保持锁定。'
        continue
    fi
    kill -0 "$scene" 2>/dev/null || break
    motion_log '等待窗口显示“STOP 已连接”后再发送新目标。'
    (source cad_teb/scripts/env.sh; exec /usr/bin/python3 -u control/nx_guard.py) >>"$log/navigation.log" 2>&1 &
    panel=$!
    wait -n -p ended "$core" "$scene" "$panel" || true
    if [[ $ended != "$panel" ]]; then
        kill "$panel" 2>/dev/null || true
        wait "$panel" || true
    fi
    panel=
    if [[ $ended == "$scene" ]]; then
        scene=
        break
    elif [[ $ended == "$core" ]]; then
        motion_log 'NX 代理连接中断'
        core=
    else
        motion_log 'STOP 窗口或运控连接已结束'
    fi
done
