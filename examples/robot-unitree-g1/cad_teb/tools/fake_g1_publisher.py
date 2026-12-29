#!/usr/bin/env python3
"""Publish the trial's ROS inputs for a local controller smoke test.

No robot or SDK is involved. Run in a scratch ROS domain together with
cad_teb.controller and a stub unitree_sdk2py. The timeline follows the field
procedure: preflight, empty HOLD check, goal and path, press HOLD to move.
"""

import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32
from std_srvs.srv import Trigger


def main():
    rclpy.init()
    node = rclpy.create_node('fake_g1_publisher')
    hold = node.create_publisher(Bool, '/lab_trial/cmd_vel_pause', 1)
    goal_pub = node.create_publisher(PoseStamped, '/goal_pose', 1)
    path_pub = node.create_publisher(Path, '/global_planner/path', 1)
    cmd_pub = node.create_publisher(Twist, '/lab_preview/cmd_vel', 1)
    scan_pub = node.create_publisher(LaserScan, '/cad_scan_fusion', qos_profile_sensor_data)
    pose_pub = node.create_publisher(Odometry, '/baselink2map', qos_profile_sensor_data)
    quality_pub = node.create_publisher(Float32, '/localization_3d_confidence', qos_profile_sensor_data)

    def cancel(request, response):
        print('FAKE_CANCEL', flush=True)
        response.success = True
        response.message = 'Planning cancelled'
        return response

    node.create_service(Trigger, '/teb_polar_node/cancel_planning', cancel)

    pose = Odometry()
    pose.header.frame_id = 'map'
    pose.child_frame_id = 'base_link'
    pose.pose.pose.orientation.w = 1.0

    scan = LaserScan()
    scan.header.frame_id = 'livox_frame'
    scan.ranges = [1.0] * 384

    quality = Float32(data=.99)
    twist = Twist()
    twist.linear.x = .2

    goal = PoseStamped()
    goal.header.frame_id = 'map'
    goal.pose.position.x = .6
    goal.pose.orientation.w = 1.0

    goal_path = Path()
    goal_path.header.frame_id = 'map'
    for x in (0., .3, .6):
        pose_stamped = PoseStamped()
        pose_stamped.header.frame_id = 'map'
        pose_stamped.pose.position.x = x
        pose_stamped.pose.orientation.w = 1.0
        goal_path.poses.append(pose_stamped)

    start = time.monotonic()
    next_publish = start
    goal_sent = False
    deadline = start + 15.
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            now = time.monotonic() - start
            if time.monotonic() >= next_publish:
                button_down = 6.0 <= now < 6.6 or now >= 7.0
                hold.publish(Bool(data=not button_down))
                cmd_pub.publish(twist)
                scan_pub.publish(scan)
                pose_pub.publish(pose)
                quality_pub.publish(quality)
                if now >= 6.8 and not goal_sent and not button_down:
                    goal.header.stamp = node.get_clock().now().to_msg()
                    goal_pub.publish(goal)
                    path_pub.publish(goal_path)
                    goal_sent = True
                    print('FAKE_GOAL_PATH', round(now, 2), flush=True)
                next_publish += .05
            rclpy.spin_once(node, timeout_sec=.005)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
