#!/bin/bash
# Runs on the NX host from ~/.local/share/robonix-g1/core.
set -eo pipefail
umask 077
exec 8>../control.lock
flock -n 8
owner=${1:?}
[[ $owner =~ ^[0-9a-f]{32}$ ]] || exit 2
case ${2:-check} in
    check) check=1; motion=false; confirm= ;;
    AUTO) check=0; motion=true; confirm=AUTO ;;
    *) exit 2 ;;
esac
# LocoClient calls getpwuid() even when Docker accepts a numeric --user.
image=d435i-webstream:humble
uid=$(id -u)
gid=$(id -g)
passwd=$(mktemp "$PWD/.passwd.XXXXXXXX")
trap 'unlink "$passwd"' EXIT
docker run --rm --network none --entrypoint cat "$image" /etc/passwd >"$passwd"
if ! grep -q "^[^:]*:[^:]*:$uid:" "$passwd"; then
    printf 'robonix:x:%s:%s::/work:/usr/sbin/nologin\n' "$uid" "$gid" >>"$passwd"
fi
docker run -i -e G1_LAPTOP_PROXY="${3:-0}" --label "g1.session=$owner" --rm --init --name g1-robonix-core --network host --user "$uid:$gid" \
    -v "$passwd:/etc/passwd:ro" \
    -v "$PWD:/work" -v "$(realpath ../current):/sdk:ro" \
    -v "$HOME/unitree_sdk2/thirdparty/lib/aarch64:/dds:ro" \
    -e HOME=/work -e G1_ONBOARD_CHECK="$check" -e G1_ALLOW_MOTION="$motion" -e G1_NX_CONFIRM="$confirm" -e G1_ARM_ACTIONS_ENABLED=false \
    -w /work/src/examples/robot-unitree-g1 --entrypoint bash "$image" -c '
        set -eo pipefail
        getent passwd "$(id -u)" >/dev/null
        source /opt/ros/humble/setup.bash
        export PATH=/work/src/target/debug:$PATH OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
        export ROBONIX_SOURCE_PATH=/work/src ROBONIX_DEPLOY_DIR=$PWD ROBONIX_ATLAS=127.0.0.1:50051
        export PYTHONPATH=/work/src/pylib/robonix-api:$PYTHONPATH
        export FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/cad_teb/rbnx-build/nx.xml
        if [[ $G1_LAPTOP_PROXY == 1 ]]; then
            export ROBONIX_CAPABILITY_ID=cad_teb PYTHONPATH=$PWD/packages/g1_chassis:$PYTHONPATH
            source cad_teb/scripts/env.sh
            exec python3 -u -m control.nx_navigation
        fi
        rbnx setup
        exec rbnx boot --no-update-check -f "$PWD/core.yaml"
    '
