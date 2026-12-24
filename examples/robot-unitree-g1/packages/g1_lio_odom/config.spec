required:
  lidar_topic:
    type: string
    description: Absolute raw Mid360 PointCloud2 topic with per-point timestamps in nanoseconds.
  sensor_providers:
    type: object
    description: Set imu to the Atlas provider ID of the Mid360 IMU in g.
