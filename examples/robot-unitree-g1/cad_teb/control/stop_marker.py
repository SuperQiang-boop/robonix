"""Mark the exact scan ray responsible for a clearance stop."""
import math

from visualization_msgs.msg import Marker, MarkerArray


def show_stop(node, publisher, scan):
    distance = min(scan.ranges)
    index = scan.ranges.index(distance)
    angle = scan.angle_min + index * scan.angle_increment
    if not (0 < distance <= .5 and math.isfinite(angle) and scan.angle_increment > 0):
        node.get_logger().warning('Invalid scan geometry, cannot mark stop point')
        return
    node.get_logger().warning(
        f'scan stop: ray={index} range={distance:.3f} m angle={math.degrees(angle):.1f} deg '
        f'frame={scan.header.frame_id}')
    markers = MarkerArray()
    for i, kind in enumerate((Marker.SPHERE, Marker.TEXT_VIEW_FACING)):
        marker = Marker(header=scan.header, ns='scan_stop', id=i, type=kind)
        marker.pose.orientation.w = 1.
        marker.pose.position.x = distance * math.cos(angle)
        marker.pose.position.y = distance * math.sin(angle) + .14*i
        marker.pose.position.z = .06
        marker.scale.x = marker.scale.y = marker.scale.z = .11
        marker.color.r = marker.color.a = 1.
        if i:
            marker.color.g = marker.color.b = 1.
            marker.text = f'STOP {distance:.3f} m'
        marker.lifetime.sec = 15
        markers.markers.append(marker)
    publisher.publish(markers)
