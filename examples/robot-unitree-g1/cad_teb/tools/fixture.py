"""Synthetic data for the separate domain 89 preview integration test."""
import array
import math
import os
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from PIL import Image
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32
from tf2_ros import StaticTransformBroadcaster

if os.environ.get('ROS_DOMAIN_ID') != '89':
    raise SystemExit('test domain 89 required')
rclpy.init()
n = rclpy.create_node('cad_teb_synthetic_test')
pose = Odometry()
pose.header.frame_id = 'map'
pose.child_frame_id = 'base_link'
p = pose.pose.pose
p.position.x, p.position.y = -6., -2.
p.orientation.z = p.orientation.w = math.sqrt(.5)
tf = TransformStamped()
tf.header.frame_id, tf.child_frame_id = 'map', 'base_link'
tf.header.stamp = n.get_clock().now().to_msg()
tf.transform.translation.x, tf.transform.translation.y = -6., -2.
tf.transform.rotation = p.orientation
sender = StaticTransformBroadcaster(n)
sender.sendTransform(tf)
scan = LaserScan()
scan.header.frame_id = 'livox_frame'
scan.angle_min, scan.angle_max = -math.pi, math.pi
scan.angle_increment = math.tau/384
scan.range_min, scan.range_max = .1, 10.
scan.ranges = [4.] * 384
grid = OccupancyGrid()
grid.header.frame_id = 'map'
grid.header.stamp = tf.header.stamp
grid.info.resolution = .05
grid.info.origin.position.x, grid.info.origin.position.y = -21.30, -14.20
grid.info.origin.orientation.w = 1.
a = np.asarray(Image.open(Path('../pcb_map/grids_2d/5l_lab/map.pgm')))[::-1]
grid.info.height, grid.info.width = a.shape
grid.data = array.array('b', np.where(a<90,100,np.where(a>205,0,-1)).astype('int8').tobytes())
pub = n.create_publisher(OccupancyGrid, '/map_2d', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
pub.publish(grid)
streams = [(n.create_publisher(type(m),t,1),m) for t,m in [
    ('/baselink2map',pose),('/odom2map',Odometry()),('/cad_scan_fusion',scan),
    ('/localization_3d_confidence', Float32(data=1.))]]


def update():
    for publisher, msg in streams:
        if hasattr(msg, 'header'):
            msg.header.stamp = n.get_clock().now().to_msg()
        publisher.publish(msg)


n.create_timer(.1, update)
rclpy.spin(n)
