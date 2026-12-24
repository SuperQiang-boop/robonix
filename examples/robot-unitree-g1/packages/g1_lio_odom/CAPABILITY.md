# G1 Point-LIO

`g1_lio_odom` provides `robonix/primitive/chassis/odom` as reliable ROS 2 `nav_msgs/Odometry` on `/point_lio/odom`. The pose and TF share a timestamp and frames `odom` and `base_footprint`. Velocity is in the child frame. RTAB-Map handles global corrections.

Build with `bash scripts/build.sh` in this directory. During activation the primitive resolves `sensor_providers.imu` via Atlas and reads `lidar_topic` directly because the lidar capability carries the gravity-aligned cloud. The G1 URDF must connect `livox_frame`, `mid360_upright` and `base_footprint`. Keep the robot stationary until the first valid estimate. The estimator runs as a child process and exits on deactivation or shutdown. Loss of estimates for two seconds stops the primitive. Restart from rest after checking sensors and TF.
