# Source from the deployment directory. Pin the Wi-Fi connections to known wired keys.
export RK_HOST=orangepi@${RK_WIFI_IP:-192.168.123.200}
export NX_HOST=unitree@${NX_WIFI_IP:-192.168.101.148}
export G1_WIFI_PROFILE="$PWD/cad_teb/wifi.xml"
export FASTRTPS_DEFAULT_PROFILES_FILE="$G1_WIFI_PROFILE"
export G1_WIFI_SSH="$PWD/cad_teb/rbnx-build/wifi.conf"
cat >"$G1_WIFI_SSH" <<CONF
Host 192.168.123.200
    ProxyJump $NX_HOST
Host ${RK_HOST#*@}
    HostKeyAlias 192.168.123.200
Host ${NX_HOST#*@}
    HostKeyAlias 192.168.123.164
Host *
    StrictHostKeyChecking yes
    BatchMode yes
    ServerAliveInterval 3
    ServerAliveCountMax 3
    ConnectTimeout 5
CONF
