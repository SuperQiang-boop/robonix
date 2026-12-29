import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from grid_plan import Grid


class GridTests(unittest.TestCase):
    def test_pgm_rows_and_unknown_cells(self):
        with TemporaryDirectory() as name:
            root = Path(name)
            (root / "map.yaml").write_text(
                "origin: [-1, -1, 0]\nresolution: 1\nmode: trinary\nnegate: 0\n"
                "image: map.pgm\nfree_thresh: 0.196\noccupied_thresh: 0.65\n"
            )
            (root / "map.pgm").write_bytes(b"P5\n2 2\n255\n" + bytes([254, 205, 0, 254]))
            grid = Grid.load(root / "map.yaml", 0.)
            self.assertEqual(grid.open.tolist(), [[False, True], [True, False]])
            self.assertFalse(grid.clear_segment((-.5, .5), (.5, -.5)))

    def test_world_coordinates(self):
        grid = Grid(np.ones((5, 8), bool), (-2., -1.), .5, 0.)
        self.assertEqual(grid.cell((-.6, .1)), (2, 2))
        self.assertEqual(grid.center((2, 2)), (-.75, .25))
        with self.assertRaisesRegex(ValueError, "start"):
            grid.plan((-2.01, 0), (0., 0.))

    def test_detour_and_closed_corridor(self):
        free = np.ones((7, 7), bool)
        free[1:, 3] = False
        route = Grid(free, (0, 0), 1., 0.).plan((1, 4), (5, 4))
        self.assertIn((3.5, .5), route)
        grid = Grid(free, (0, 0), 1., 0.)
        self.assertFalse(grid.clear_segment((1, 4), (5, 4)))
        self.assertTrue(grid.clear_segment((1, .5), (5, .5)))
        self.assertFalse(grid.clear_segment((1, .5), (-.1, .5)))
        free[0, 3] = False
        with self.assertRaisesRegex(ValueError, "no path"):
            Grid(free, (0, 0), 1., 0.).plan((1, 4), (5, 4))

    def test_no_corner_cut(self):
        with self.assertRaisesRegex(ValueError, "no path"):
            Grid(np.eye(2, dtype=bool), (0, 0), 1., 0.).plan((0, 0), (1, 1))

    def test_inflation_blocks_wall_and_boundary(self):
        free = np.ones((9, 9), bool)
        free[4, 4] = False
        grid = Grid(free, (0, 0), 1., 1.)
        for goal in ((5, 4), (0, 4), (4, 4)):
            with self.assertRaisesRegex(ValueError, "goal"):
                grid.plan((2, 2), goal)
