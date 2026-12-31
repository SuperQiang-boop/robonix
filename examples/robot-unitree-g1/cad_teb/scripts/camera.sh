#!/bin/bash
# Executed on Jetson. A re-enumerated UVC device can have gaps in its video indices.
set -eo pipefail
shopt -s nullglob
for i in {1..10}; do
    devices=()
    for usb in /sys/bus/usb/devices/*; do
        [[ -r "$usb/idVendor" && -r "$usb/idProduct" ]] || continue
        [[ $(<"$usb/idVendor") == 8086 && $(<"$usb/idProduct") == 0b3a ]] || continue
        printf -v path '/dev/bus/usb/%03d/%03d' "$(<"$usb/busnum")" "$(<"$usb/devnum")"
        [[ -c "$path" ]] || continue
        devices+=("--device=$path")
        for node in "$usb":*/video4linux/video*; do
            video=/dev/${node##*/}
            [[ -c "$video" ]] && devices+=("--device=$video")
        done
    done
    if (( ${#devices[@]} >= 7 )); then break; fi
    echo "Waiting for D435i USB and six video nodes ($i/10)" >&2
    sleep 5
done
(( ${#devices[@]} >= 7 )) || exit 1
echo "D435i: ${devices[*]}"
name=g1_p0_depth
limit=exec
if [[ ${1:-} == --check ]]; then
    name=g1_p0_depth_check
    limit='timeout -k 3 18'
fi
docker run -i --name "$name" --rm --network host "${devices[@]}" -v /run/udev:/run/udev:ro -v /home/unitree/g1_camera_direct67_20261106:/camera:ro -e RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS -e ROS_DOMAIN_ID=87 -e FASTRTPS_DEFAULT_PROFILES_FILE=/camera/dds.xml --entrypoint /bin/bash d435i-webstream:humble -s <<SH
source /opt/ros/humble/setup.bash
$limit ros2 launch /camera/rs_direct67.launch.py camera_namespace:=g1_depth_preview camera_name:=d435i_preview serial_no:=_338622073997 enable_depth:=true enable_color:=true rgb_camera.color_profile:=640x480x15 enable_infra1:=false enable_infra2:=false enable_gyro:=false enable_accel:=false align_depth.enable:=true pointcloud.enable:=false decimation_filter.enable:=false depth_module.depth_profile:=640x480x15 depth_module.global_time_enabled:=true
SH
