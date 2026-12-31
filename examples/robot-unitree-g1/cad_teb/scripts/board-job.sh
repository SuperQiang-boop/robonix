# Run the board process independently of the laptop's SSH log reader.
board_job() {
    local host=$1 job=$2 command=$3
    local remote=(ssh ${G1_WIFI_SSH:+-F "$G1_WIFI_SSH"} -o BatchMode=yes -o ConnectTimeout=5 "$host")
    if [[ ${G1_ONBOARD_CHECK:-} != 1 ]]; then
        "${remote[@]}" "$command"
        return
    fi
    local worker
    worker=$(cat "$cad_dir/scripts/board-log.py")
    printf -v command '%q' "$command"
    "${remote[@]}" "set -e; umask 077; mkdir -p ~/.local/state/g1; cd ~/.local/state/g1
        file=\$(mktemp $job.XXXXXXXX)
        cat >\$file
        nohup setsid python3 -c '$worker' $job $command <\$file >/dev/null 2>&1 &
        p=\$!
        sleep .3
        unlink \$file
        tail --pid=\$p -n +1 -F $job.log &
        reader=\$!
        rc=0
        wait \$p || rc=\$?
        wait \$reader || true
        exit \$rc"
}
