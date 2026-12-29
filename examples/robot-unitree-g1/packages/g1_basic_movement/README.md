
# G1 basic movement

Use robonix/skill/g1_basic_movement/move only on an explicit request for direct movement. Never substitute it for landmark navigation or retry a rejected request. Specify vx, vy in m/s, wz in rad/s and duration_s between 0.1 and 1 second. Planar speed must be at most 0.25 m/s, lateral speed at most 0.15 m/s and yaw rate at most 0.30 rad/s. A stale fusion scan or range at or below 0.5 m inhibits motion. No route planning or arrival verification. Use robonix/skill/g1_basic_movement/stop to interrupt.

Configure twist_in_topic to match a dedicated G1 chassis Twist input. Requires ROS 2 Humble, robonix-api, geometry_msgs and live /cad_scan_fusion LaserScan messages in livox_frame. The chassis watchdog remains enabled. Keep an independent physical stop available.

Run the hardware-free tests after building the package from this directory.

```bash
source /opt/ros/humble/setup.bash
export PYTHONPATH="$PWD:$PWD/../../../../pylib/robonix-api:$PWD/rbnx-build/codegen/proto_gen:$PWD/rbnx-build/codegen/robonix_mcp_types:$PYTHONPATH"
/usr/bin/python3 -m unittest discover -s tests
```
