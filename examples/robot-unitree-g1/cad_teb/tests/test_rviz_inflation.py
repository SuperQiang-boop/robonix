import unittest
from pathlib import Path

import numpy as np
import yaml
from PIL import Image

from grid_plan import Grid, PLANNING_RADIUS_M

try:
    from nav_msgs.msg import OccupancyGrid
    from rviz_inflation import inflation_cells
except ModuleNotFoundError as exc:
    if exc.name not in ('rclpy', 'nav_msgs', 'geometry_msgs'):
        raise
    inflation_cells = None


@unittest.skipIf(inflation_cells is None, 'source scripts/env.sh for ROS tests')
class InflationDisplay(unittest.TestCase):
    def test_layer_matches_planner_and_leaves_map_unchanged(self):
        path = Path(__file__).resolve().parents[2] / 'pcb_map/grids_2d/5l_lab/map.yaml'
        grid = Grid.load(path, PLANNING_RADIUS_M)
        with Image.open(path.with_suffix('.pgm')) as image:
            pixels = np.asarray(image)[::-1]
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.info.height, msg.info.width = pixels.shape
        msg.info.resolution = grid.resolution
        msg.info.origin.position.x, msg.info.origin.position.y = grid.origin
        msg.info.origin.orientation.w = 1.
        msg.data.frombytes(np.where(pixels == 254, 0, np.where(pixels == 0, 100, -1)).astype('int8').tobytes())
        original = msg.data.tobytes()
        layer = inflation_cells(msg)
        self.assertEqual(msg.data.tobytes(), original)
        self.assertEqual(layer.header.frame_id, 'map')
        self.assertAlmostEqual(layer.cell_width, grid.resolution)
        self.assertAlmostEqual(layer.cell_height, grid.resolution)
        expected = (pixels == 254) & ~grid.open
        self.assertEqual(len(layer.cells), expected.sum())
        self.assertTrue(all(expected[y, x] for x, y in
                            (grid.cell((p.x, p.y)) for p in layer.cells)))
        config = yaml.safe_load((Path(__file__).parents[1] / 'preview.rviz').read_text())
        display, = [d for d in config['Visualization Manager']['Displays']
                    if d.get('Topic', {}).get('Value') == '/cad_teb/static_inflation']
        self.assertTrue(display['Enabled'])
        self.assertEqual(display['Topic']['Durability Policy'], 'Transient Local')
