"""Per-goal timing and guarded steering for the 5l_lab planner."""
import math
import re

from .steering import Steering, wrap, yaw


NAVIGATION_PREFIX = 'navigation,'


class Timing:
    def __init__(self):
        self.first = self.last = None
        self.count = self.max_gap = 0
        self.samples = []

    def output(self, now):
        if self.first is None:
            self.first = now
        else:
            self.max_gap = max(self.max_gap, now - self.last)
        self.last = now
        self.count += 1

    def optimization(self, text):
        m = re.search(r'TEB optimization: total=([0-9]+(?:\.[0-9]+)?)ms', text)
        if m:
            self.samples.append(float(m[1]))

    def report(self):
        span = self.last - self.first if self.count else 0
        hz = (self.count - 1) / span if span > 0 else 0
        text = (f'outputs={self.count} hz={hz:.2f} max_gap_ms={1000*self.max_gap:.1f} '
                f'optimization_samples={len(self.samples)}')
        if self.samples:
            text += (f' mean_ms={sum(self.samples)/len(self.samples):.1f}'
                     f' max_ms={max(self.samples):.1f}')
        return text


class Approach:
    def __init__(self, start, goal, grid):
        self.grid = grid
        self.goal = goal
        self.previous = start
        self.steering = Steering()
        self.settled = None

    def update(self, pose, ranges, cmd, now, pose_at, cmd_at):
        p, g = pose.position, self.goal.position
        prev = self.previous
        if (math.hypot(p.x-prev.position.x, p.y-prev.position.y) > .22 or
                abs(wrap(yaw(pose.orientation)-yaw(prev.orientation))) > math.radians(20)):
            return 'pose discontinuity'
        self.previous = pose
        if len(ranges) != 384 or not all(math.isfinite(r) and r > .5 for r in ranges):
            return 'scan clearance'
        if not self.grid.clear_segment((p.x, p.y), (g.x, g.y)):
            return 'static corridor blocked'
        if not all(math.isfinite(x) for x in cmd):
            return 'invalid command'
        if (math.hypot(p.x-g.x, p.y-g.y) <= .20 and
                abs(wrap(yaw(pose.orientation)-yaw(self.goal.orientation))) <= .25):
            if self.settled is None:
                self.settled = pose_at
            return '已到达' if pose_at-self.settled >= .5 else (0., 0., 0.)
        self.settled = None
        if now-cmd_at > 1.0:
            return 'TEB output stale'
        if now-cmd_at > .30:
            return 0., 0., 0.
        output = self.steering.update(pose, self.goal, cmd, now, pose_at, cmd_at)
        if isinstance(output, str):
            return output
        x, y, w = output
        return x, max(-.15, min(.15, y)), w
