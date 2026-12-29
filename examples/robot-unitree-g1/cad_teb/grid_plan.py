"""Offline A* verification on axis-aligned trinary G1 maps. No ROS or SDK."""

import argparse
import heapq
import math
from pathlib import Path

import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt


PLANNING_RADIUS_M = 0.35


class Grid:
    def __init__(self, free, origin, resolution, radius):
        if not (math.isfinite(radius) and radius >= 0 and math.isfinite(resolution) and resolution > 0):
            raise ValueError("invalid radius or resolution")
        self.origin = origin
        self.resolution = resolution
        # Treat unknown and the entire map exterior as occupied. Include the
        # occupied pixel's half diagonal when measuring clearance to its center.
        distances = distance_transform_edt(np.pad(free, 1))[1:-1, 1:-1]
        self.open = distances > radius / resolution + math.sqrt(.5)

    @classmethod
    def load(cls, yaml_path, radius):
        cfg = yaml.safe_load(yaml_path.read_text())
        x, y, yaw = cfg["origin"]
        if yaw != 0 or cfg["mode"] != "trinary" or cfg["negate"] != 0:
            raise ValueError("unsupported map geometry or encoding")
        if not 0 < cfg["free_thresh"] < cfg["occupied_thresh"] < 1:
            raise ValueError("invalid occupancy thresholds")
        with Image.open(yaml_path.parent / cfg["image"]) as image:
            if image.mode != "L":
                raise ValueError("expected 8-bit grayscale map")
            free = np.asarray(image)[::-1] > 255 * (1 - cfg["free_thresh"])
        return cls(free, (x, y), cfg["resolution"], radius)

    def cell(self, point):
        return tuple(math.floor((v - o) / self.resolution) for v, o in zip(point, self.origin))

    def center(self, cell):
        return tuple(o + (i + .5) * self.resolution for i, o in zip(cell, self.origin))

    def clear_segment(self, start, goal):
        """Check the straight trial corridor, including diagonal corner crossings."""
        height, width = self.open.shape
        if not all(map(math.isfinite, (*start, *goal))):
            return False
        distance = math.dist(start, goal)
        if distance > math.hypot(height, width) * self.resolution:
            return False
        count = max(1, math.ceil(2 * distance / self.resolution))
        u, v = self.cell(start)
        for i in range(count + 1):
            x, y = self.cell((a + (b - a) * i / count for a, b in zip(start, goal)))
            if not (0 <= x < width and 0 <= y < height):
                return False
            if not (self.open[y, x] and self.open[y, u] and self.open[v, x]):
                return False
            u, v = x, y
        return True

    def plan(self, start, goal):
        start, goal = self.cell(start), self.cell(goal)
        height, width = self.open.shape
        for name, (x, y) in (("start", start), ("goal", goal)):
            if not (0 <= x < width and 0 <= y < height and self.open[y, x]):
                raise ValueError(f"{name} outside traversable area")

        queue = [(0., 0., start)]
        costs = {start: 0.}
        parent = {start: None}
        while queue:
            _, cost, current = heapq.heappop(queue)
            if cost != costs[current]:
                continue
            if current == goal:
                points = []
                while current is not None:
                    points.append(self.center(current))
                    current = parent[current]
                return points[::-1]
            x, y = current
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1),
                           (1, 1), (1, -1), (-1, 1), (-1, -1)):
                a, b = neighbor = (x + dx, y + dy)
                if not (0 <= a < width and 0 <= b < height and self.open[b, a]):
                    continue
                if dx and dy and not (self.open[b, x] and self.open[y, a]):
                    continue
                new = cost + math.hypot(dx, dy)
                if new < costs.get(neighbor, math.inf):
                    parent[neighbor] = current
                    costs[neighbor] = new
                    heapq.heappush(queue, (new + math.dist(neighbor, goal), new, neighbor))
        raise ValueError("no path")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", type=Path)
    parser.add_argument("--radius", type=float, required=True)
    parser.add_argument("--start", nargs=2, type=float, required=True)
    parser.add_argument("--goal", nargs=2, type=float, required=True)
    args = parser.parse_args()
    grid = Grid.load(args.map, args.radius)
    try:
        route = grid.plan(args.start, args.goal)
    except ValueError as exc:
        parser.error(str(exc))
    length = sum(math.dist(a, b) for a, b in zip(route, route[1:]))
    print(f"{len(route)} cells, {length:.3f} m", route[0], route[-1])
