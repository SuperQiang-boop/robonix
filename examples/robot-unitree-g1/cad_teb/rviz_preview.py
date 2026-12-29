"""Forward isolated RViz preview clicks through Atlas. Never publish chassis commands."""
import os
import time

import navigation_pb2
import rclpy
from geometry_msgs.msg import PoseStamped
from verify import call

port = '50051' if os.environ.get('G1_CAD_PREVIEW') == '1' else '50187'
if (os.environ.get('ROBONIX_ATLAS'), os.environ.get('ROS_DOMAIN_ID')) != ('127.0.0.1:'+port,'87'):
    raise SystemExit('preview instance only')


def click(goal):
    stamp = goal.header.stamp
    if goal.header.frame_id != 'map' or abs(time.time()-stamp.sec-stamp.nanosec*1e-9)>1:
        return
    request = navigation_pb2.Navigate_Request()
    request.goal.header.frame_id = 'map'
    for field, names in [('position','xyz'),('orientation','xyzw')]:
        for name in names:
            setattr(getattr(request.goal.pose,field),name,getattr(getattr(goal.pose,field),name))
    try:
        result = call('cad_teb','robonix/service/navigation/navigate','Navigate',request)
        if not result.accepted:
            node.get_logger().warning(result.detail)
    except Exception as exc:
        node.get_logger().error(str(exc))


rclpy.init()
node = rclpy.create_node('rviz_cad_teb_preview')
node.create_subscription(PoseStamped, '/cad_teb/goal_pose', click, 1)
rclpy.spin(node)
