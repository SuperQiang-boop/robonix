cd "$(dirname "${BASH_SOURCE[0]}")/.."
export ROBONIX_SOURCE_PATH="$(realpath ../../..)"
export ROBONIX_DEPLOY_DIR="$(realpath ..)"
export ROBONIX_ATLAS="${ROBONIX_ATLAS:-127.0.0.1:50187}"
export ROBONIX_ADVERTISE_HOST=127.0.0.1 ROBONIX_PROVIDER_BIND_HOST=127.0.0.1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-87}" ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOG_DIR="$PWD/rbnx-build/roslog"
if [[ -n ${G1_WIFI_PROFILE:-} ]]; then export FASTRTPS_DEFAULT_PROFILES_FILE="$G1_WIFI_PROFILE"
elif test -r "$HOME/fastdds_whitelist.xml"; then export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/fastdds_whitelist.xml"; fi
source /opt/ros/humble/setup.bash
gen="$PWD/rbnx-build/codegen"
source "$gen/ros2_idl/install/local_setup.bash"
export PYTHONPATH="$ROBONIX_SOURCE_PATH/system/scene:$ROBONIX_SOURCE_PATH/pylib/robonix-api:$gen/proto_gen:$gen/robonix_mcp_types:$PYTHONPATH"
export PYTHONDONTWRITEBYTECODE=1
