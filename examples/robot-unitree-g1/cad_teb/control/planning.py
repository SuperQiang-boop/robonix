"""Per-goal timing and guarded steering for the 5l_lab planner."""
from bisect import bisect_right
import math
import re

from .steering import Steering, wrap, yaw


NAVIGATION_PREFIX = 'navigation,'
TEB_MAX_AGE_S = 1.0
REPLAN_OFFSET_M = .35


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
    def __init__(self, start, goal, grid, route=None, region=None):
        self.grid = grid
        self.goal = goal
        self.region = region
        self.corrections = 0
        self.low_speed_start = None
        self.end = False
        self.diagnostic = ''
        self.previous = start
        self.route = route or [(start.position.x, start.position.y), (goal.position.x, goal.position.y)]
        self.cursor = 0
        self.arc = [0.]
        for a, b in zip(self.route, self.route[1:]):
            if not grid.clear_segment(a, b):
                raise ValueError('static route blocked')
            self.arc.append(self.arc[-1] + math.dist(a, b))
        self.steering = Steering(autonomous=True)
        self.settled = None
        self.last_inside_at = None
        self.replan_at = None
        self.offset = 0.

    def lookahead(self, xy):
        # Limit progress along the route so a nearby return leg cannot skip a bend.
        start = self.cursor
        stop = bisect_right(self.arc, self.arc[start] + .45)
        i = min(range(start, stop), key=lambda k: math.dist(xy, self.route[k]))
        self.offset = math.dist(xy, self.route[i])
        if self.offset > REPLAN_OFFSET_M:
            return None
        self.cursor = i
        last = len(self.route) - 1
        first = min(i + 1, last)
        far = max(first, bisect_right(self.arc, self.arc[i] + .60) - 1)
        for k in range(far, first - 1, -1):
            if self.grid.clear_segment(xy, self.route[k]):
                # Follow the visible chord. Adding the full lateral offset assumes a
                # right-angle return to the nearest cell and penalizes each footfall.
                remaining = math.dist(xy, self.route[k]) + self.arc[-1] - self.arc[k]
                return self.route[k], remaining, k == last
        return None

    def check_pose_and_scan(self, pose, ranges):
        p = pose.position
        prev = self.previous
        if (math.hypot(p.x-prev.position.x, p.y-prev.position.y) > .22 or
                abs(wrap(yaw(pose.orientation)-yaw(prev.orientation))) > math.radians(20)):
            return 'pose discontinuity'
        self.previous = pose
        if len(ranges) != 384 or not all(math.isfinite(r) and r > .5 for r in ranges):
            return 'scan clearance'
        xy = (p.x, p.y)
        if not self.grid.clear_segment((prev.position.x, prev.position.y), xy):
            return f'static corridor blocked: measured segment to ({p.x:.3f},{p.y:.3f})'

    def update(self, pose, ranges, cmd, now, pose_at, cmd_at):
        reason = self.check_pose_and_scan(pose, ranges)
        if reason:
            return reason
        p, g = pose.position, self.goal.position
        xy = (p.x, p.y)
        turning = self.steering.turning
        if not all(math.isfinite(x) for x in cmd):
            return 'invalid command'
        if (self.region or self.replan_at is not None) and now-cmd_at >= TEB_MAX_AGE_S:
            return 'TEB output stale'
        if self.region:
            from scene_service.geometry import point_in_polygon
            inside = point_in_polygon(p.x, p.y, self.region)
        else:
            inside = None
        if inside:
            self.replan_at = None
            self.steering.mode = '停车确认入区'
            if self.settled is None or not 0 <= pose_at-self.last_inside_at <= .30:
                self.settled = pose_at
            self.last_inside_at = pose_at
            self.remaining = 0.
            self.diagnostic = (
                f'xy=({p.x:.3f},{p.y:.3f}) goal_m={math.dist(xy, (g.x, g.y)):.3f} '
                f'remaining_m=0 yaw_deg={math.degrees(yaw(pose.orientation)):.1f} '
                f'goal_error_deg={math.degrees(wrap(yaw(self.goal.orientation)-yaw(pose.orientation))):.1f} '
                f'inside=True stable_s={pose_at-self.settled:.3f}')
            return '已到达' if pose_at-self.settled >= .5 else (0., 0., 0.)
        if self.region and self.settled is not None:
            self.diagnostic = f'xy=({p.x:.3f},{p.y:.3f}) inside=False'
            self.settled = None
            self.replan_at = now + .25
            self.steering.mode = '到达未稳定，等待重新规划'
        if self.replan_at is not None:
            return 0., 0., 0.
        # Keep the same waypoint throughout a pivot, even if footsteps move off the old route.
        if not turning:
            self.ahead = self.lookahead(xy)
            if self.ahead is None and self.offset > REPLAN_OFFSET_M:
                self.steering.mode = f'偏移 {self.offset:.3f} m，等待重新规划'
                self.replan_at = now + .25
                return 0., 0., 0.
            if not self.ahead:
                return f'static corridor blocked: no visible lookahead at ({p.x:.3f},{p.y:.3f})'
        aim, remaining, final = self.ahead
        if turning:
            remaining = math.dist(xy, aim) + self.tail
        else:
            self.tail = remaining - math.dist(xy, aim)
        self.remaining = remaining
        distance = math.hypot(p.x-g.x, p.y-g.y)
        heading = yaw(pose.orientation)
        goal_error = wrap(yaw(self.goal.orientation) - heading)
        # Keep a point goal's heading during foot sway, without relaxing arrival.
        self.end = (not self.region and final and
                    (distance <= .20 or (self.end and turning and distance <= .25)))
        target = yaw(self.goal.orientation) if self.end else math.atan2(aim[1]-p.y, aim[0]-p.x)
        error = wrap(target-heading)
        self.diagnostic = (
            f'xy=({p.x:.3f},{p.y:.3f}) goal_m={distance:.3f} remaining_m={remaining:.3f} '
            f'yaw_deg={math.degrees(heading):.1f} target_deg={math.degrees(target):.1f} '
            f'error_deg={math.degrees(error):.1f} goal_error_deg={math.degrees(goal_error):.1f} '
            f'inside={inside} corrections={self.corrections}')
        if not self.region and final and distance <= .20 and abs(goal_error) <= .25:
            if self.settled is None:
                self.settled = pose_at
            self.steering.mode = '停车确认到达'
            return '已到达' if pose_at-self.settled >= .5 else (0., 0., 0.)
        if self.settled is not None:
            self.settled = None
            self.replan_at = now + .25
            self.steering.mode = '到达未稳定，等待重新规划'
            return 0., 0., 0.
        if now-cmd_at >= TEB_MAX_AGE_S:
            return 'TEB output stale'
        output = self.steering.update(pose, self.goal, cmd, now, pose_at, cmd_at,
                                      aim=aim, remaining=remaining, final=final, end=self.end)
        if (output == '已越过目标方向' and final and distance <= .40
                and abs(error) <= math.radians(30) and self.corrections < 2):
            self.corrections += 1
            self.steering.mode = '越过目标方向，停车复核'
            self.replan_at = now + .25
            return 0., 0., 0.
        if isinstance(output, str):
            return output
        if turning and not self.steering.turning:
            self.replan_at = self.steering.settle
            return 0., 0., 0.
        x, y, w = output
        # Replan a stalled approach without amplifying a deliberate TEB slowdown.
        if distance > .40 and 0 < math.hypot(x, y) <= .05 and abs(w) < .25:
            if self.low_speed_start is None:
                self.low_speed_start = pose_at, xy, heading
            since, origin, initial = self.low_speed_start
            if math.dist(xy, origin) >= .02 or abs(wrap(heading-initial)) >= math.radians(5):
                self.low_speed_start = pose_at, xy, heading
            elif pose_at-since >= 2.:
                return 'TEB 小速度未起步'
        else:
            self.low_speed_start = None
        a, b = xy
        for _ in range(math.ceil(TEB_MAX_AGE_S / .1)):
            c, s = math.cos(heading), math.sin(heading)
            nxt = (a + .1*(x*c-y*s), b + .1*(x*s+y*c))
            if not self.grid.clear_segment((a, b), nxt):
                return f'static corridor blocked: projected segment to ({nxt[0]:.3f},{nxt[1]:.3f})'
            a, b = nxt
            heading += .1*w
        return x, y, w
