# Sourced by unified.sh while the laptop owns boot.lock.
export G1_SESSION
G1_SESSION=$(tr -d '-' </proc/sys/kernel/random/uuid)
rk=(ssh -F "$G1_WIFI_SSH" "$RK_HOST" docker exec g1_p0_retry)
cleanup_session() {
    if [[ -n ${check:-} ]]; then kill "$check" 2>/dev/null || true; wait "$check" || true; fi
    if [[ -n ${boot:-} ]]; then kill "$boot" 2>/dev/null || true; wait "$boot" || true; fi
    if [[ -n ${relay:-} ]]; then kill "$relay" 2>/dev/null || true; wait "$relay" || true; fi
    boot= relay= check=
}
trap cleanup_session EXIT
trap 'exit 130' INT TERM
while true; do
    if $reuse; then
        mode=$("${rk[@]}" cat /tmp/g1-planner-mode)
        if [[ $mode != 0 && $mode != 1 ]]; then exit 1; fi
        restart=false
        if $auto && [[ $mode == 1 ]]; then
            local_hash=$(sha256sum cad_teb/preview.py)
            remote_hash=$("${rk[@]}" sha256sum /tmp/preview87/cad_teb/preview.py)
            if [[ ${local_hash%% *} != ${remote_hash%% *} ]]; then restart=true; fi
        elif $auto || [[ $mode == 1 ]]; then
            restart=true
        fi
        if $restart; then
            "${rk[@]}" "pkill -INT -fx 'python3 -Bu cad_teb/preview.py'"
            for i in {1..15}; do
                if ssh -F "$G1_WIFI_SSH" "$RK_HOST" 'flock -n ~/.local/state/g1/planner.lock true'; then break; fi
                sleep 1
            done
            bash cad_teb/scripts/board.sh "$planner" >"$log/board.log" 2>&1 9>&- &
            board=$!
            sleep 4
            kill -0 "$board"
        fi
    fi
    bash cad_teb/scripts/wifi-relay.sh >"$log/wifi.log" 2>&1 9>&- &
    relay=$!
    if [[ -n "$DISPLAY" ]] && ! pgrep -fx "rviz2 -d $PWD/cad_teb/preview.rviz" >/dev/null; then
        bash cad_teb/scripts/rviz.sh >"$log/rviz.log" 2>&1 9>&- &
    fi
    echo 'Waiting for 5l_lab. Confirm localization with RViz 2D Pose Estimate.'
    if $auto; then
        read -r -p '确认已定位、站稳、清场且有人持独立急停，输入 AUTO 接通语义导航底盘 ' G1_NX_CONFIRM
        [[ $G1_NX_CONFIRM == AUTO ]] || exit 2
        export G1_NX_CONFIRM
    fi
    /usr/bin/python3 cad_teb/deployment.py 9>&- &
    check=$!
    if wait -n -p finished "$check" "$relay" && [[ $finished == "$check" ]]; then
        check=
        bash cad_teb/scripts/nx-core.sh "$log" 9>&- &
        boot=$!
        wait -n -p finished "$boot" "$relay" || true
        if [[ $finished == "$boot" && ! -f $log/ready ]]; then
            echo "NX or Scene startup failed. Logs: $log" >&2
            exit 1
        fi
    else
        kill "$check" 2>/dev/null || true
        [[ $finished == "$relay" ]] || exit 1
    fi
    cleanup_session
    unset G1_NX_CONFIRM
    auto=false
    planner=live
    reuse=true
    echo '连接或操作窗口已结束。仅恢复只读模式，原目标失效。'
    sleep 3
    until ssh -F "$G1_WIFI_SSH" "$RK_HOST" 'true'; do sleep 5; done
    if ! "${rk[@]}" test -r /tmp/g1-planner-mode ||
       ! ssh -F "$G1_WIFI_SSH" "$NX_HOST" 'docker exec g1_p0_depth test -r /camera/rs_direct67.launch.py'; then
        echo '板端进程已丢失。请重新启动感知并核对定位。' >&2
        exit 1
    fi
    log=$PWD/logs/unified-$(date +%Y%m%d-%H%M%S)
    mkdir -p "$log"
    echo "Logs: $log"
done
