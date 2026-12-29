"""Pure steering logic for the G1 low-speed trial.

Extracted from logs/free-USk3tC/pivot-control.py so recorded cases can be
replayed without ROS or the Unitree SDK. Angles are radians, commands are
(vx, vy, omega) tuples, and returning a string means stop.
"""

import math


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Steering:
    """Turn in place toward the goal, then pass through the planner command."""

    def __init__(self):
        self.turning = False
        self.best = math.inf
        self.settle = None
        self.mode = "等待定位"
        self.away = None

    def update(self, p, g, cmd, now, pose_at, cmd_at):
        dx = g.position.x - p.position.x
        dy = g.position.y - p.position.y
        distance = math.hypot(dx, dy)
        heading = yaw(p.orientation)
        end = distance <= 0.2
        err = wrap((yaw(g.orientation) if end else math.atan2(dy, dx)) - heading)
        x, y, w = cmd
        if not all(map(math.isfinite, [distance, err, x, y, w])):
            return "指令或目标无效"
        if end and abs(err) <= 0.25:
            return "已到达"
        if x == y == w == 0:
            return "规划已停止"
        if end or abs(err) > math.radians(30) or (self.turning and abs(err) > math.radians(15)):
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
            if err * self.sense < 0 and abs(err) < math.radians(90):
                return "已越过目标方向"
            self.drift = math.dist(self.origin, (p.position.x, p.position.y))
            self.allowance = 0.60
            if self.drift > self.allowance:
                return "转向位移超限"
            if self.progress > math.radians(60) and abs(err) > math.radians(155):
                return "目标仍在后方"
            self.mode = "原地左转" if self.sense > 0 else "原地右转"
            # Tapering near alignment dropped below the observed starting speed.
            return 0., 0., self.sense * 0.30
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
        limit = 0.25 * math.cos(err) ** 2
        scale = max(1., math.hypot(x, y) / limit, abs(w) / 0.25)
        return x / scale, y / scale, w / scale
