"""Display only the extra clearance excluded by the CAD static planner."""
import numpy as np
import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import GridCells, OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile

from grid_plan import Grid, PLANNING_RADIUS_M


def inflation_cells(msg):
    info = msg.info
    free = np.asarray(msg.data).reshape(info.height, info.width) == 0
    origin = info.origin.position
    grid = Grid(free, (origin.x, origin.y), info.resolution, PLANNING_RADIUS_M)
    rows, cols = np.nonzero(free & ~grid.open)
    layer = GridCells(header=msg.header, cell_width=info.resolution, cell_height=info.resolution)
    for row, col in zip(rows.tolist(), cols.tolist()):
        x, y = grid.center((col, row))
        layer.cells.append(Point(x=x, y=y, z=origin.z - .03))
    return layer


def main():
    rclpy.init()
    node = rclpy.create_node('rviz_cad_inflation')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = node.create_publisher(GridCells, '/cad_teb/static_inflation', qos)

    def show(msg):
        q = msg.info.origin.orientation
        if (q.x, q.y, q.z) != (0., 0., 0.):
            node.get_logger().error('CAD requires an axis-aligned grid')
            pub.publish(GridCells(header=msg.header))
            return
        layer = inflation_cells(msg)
        pub.publish(layer)
        node.get_logger().info(f'Static inflation: {len(layer.cells)} cells, radius={PLANNING_RADIUS_M} m')

    node.create_subscription(OccupancyGrid, '/map_2d', show, qos)
    rclpy.spin(node)


if __name__ == '__main__':
    main()
