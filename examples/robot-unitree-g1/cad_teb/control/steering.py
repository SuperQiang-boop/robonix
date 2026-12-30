"""Pure steering logic for the G1 low-speed trial.

Extracted from logs/free-USk3tC/pivot-control.py so recorded cases can be
replayed without ROS or the Unitree SDK. Angles are radians, commands are
(vx, vy, omega) tuples, and returning a string means stop.
"""

import math

AUTO_LINEAR = .50
AUTO_LATERAL = .30
AUTO_PIVOT = .60
AUTO_YAW = .50


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Steering:
    """Turn in place toward the goal, then pass through the planner command."""

    def __init__(self, *, autonomous=False):
        self.autonomous = autonomous
        self.turning = False
        self.best = math.inf
        self.settle = None
        self.mode = "等待定位"
        self.away = None

    def update(self, p, g, cmd, now, pose_at, cmd_at, *, aim=None, remaining=None, final=True, end=None):
        dx = g.position.x - p.position.x
        dy = g.position.y - p.position.y
        goal_distance = distance = math.hypot(dx, dy)
        heading = yaw(p.orientation)
        if end is None:
            end = final and distance <= 0.2
        if aim is not None:
            dx, dy = aim[0] - p.position.x, aim[1] - p.position.y
            distance = remaining
        err = wrap((yaw(g.orientation) if end else math.atan2(dy, dx)) - heading)
        x, y, w = cmd
        if not all(map(math.isfinite, [distance, err, x, y, w])):
            return "指令或目标无效"
        if end and abs(err) <= 0.25:
            if math.hypot(g.position.x - p.position.x, g.position.y - p.position.y) <= .2:
                return "已到达"
            self.turning = False
            self.settle = now + .25
            self.mode = "已对准，等待规划更新"
            return 0., 0., 0.
        if x == y == w == 0:
            return "规划已停止"
        if end or abs(err) > math.radians(8 if self.turning else 15):
            if not self.turning:
                self.origin = (p.position.x, p.position.y)
                self.sense = math.copysign(1., err)
                self.last_heading = heading
                self.progress = self.furthest = 0.
                self.turning = True
            # A target behind the robot can cross the bearing wrap even as the body turns correctly.
            self.progress += self.sense * wrap(heading - self.last_heading)
            self.last_heading = heading
            self.furthest = max(self.furthest, self.progress)
            if self.furthest - self.progress > math.radians(10):
                return "实际航向反转"
            if self.progress > math.radians(200):
                return "转向超过预期"
            self.drift = math.dist(self.origin, (p.position.x, p.position.y))
            self.allowance = 0.60
            if self.drift > self.allowance:
                return "转向位移超限"
            if self.progress > math.radians(60) and abs(err) > math.radians(155):
                return "目标仍在后方"
            if err * self.sense < 0 and abs(err) < math.radians(90):
                return "已越过目标方向"
            self.mode = "原地左转" if self.sense > 0 else "原地右转"
            # Tapering near alignment dropped below the observed starting speed.
            speed = .30
            if self.autonomous and goal_distance > .40:
                speed = min(AUTO_PIVOT, max(.30, abs(err)))
            return 0., 0., self.sense * speed
        if self.turning:
            self.turning = False
            self.settle = now + 0.25
            self.best = math.inf
            self.away = None
        if self.settle is not None and min(cmd_at, pose_at) < self.settle:
            self.mode = "已对准，等待规划更新"
            return 0., 0., 0.
        if x < 0 or (x or y) and x * math.cos(err) + y * math.sin(err) <= 0:
            return "规划速度背离目标"
        # Start measuring progress only after the pivot has settled and TEB has updated.
        self.best = min(self.best, distance)
        if distance > self.best + 0.08:
            if self.away is None:
                self.away = now
            if distance > self.best + 0.16 or now - self.away > 0.3:
                return "距离持续增加，已取消"
            self.mode = "距离增加，暂停核对"
            return 0., 0., 0.
        self.away = None
        self.mode = "跟随规划"
        # Keep the original limits for HOLD and the last 40 cm of an approach.
        fraction = min(1., max(0., (goal_distance - .40) / .40)) if self.autonomous else 0.
        limit = (.25 + (AUTO_LINEAR - .25) * fraction) * math.cos(err) ** 2
        yaw_limit = .25 + (AUTO_YAW - .25) * fraction
        scale = max(1., math.hypot(x, y) / limit, abs(w) / yaw_limit)
        if self.autonomous:
            scale = max(scale, abs(y) / (.15 + (AUTO_LATERAL - .15) * fraction))
        return x / scale, y / scale, w / scale
