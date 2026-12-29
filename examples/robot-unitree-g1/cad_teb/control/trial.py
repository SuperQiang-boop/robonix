"""HOLD-gated trial monitor extracted from logs/free-USk3tC/pivot-control.py.

No ROS or Unitree SDK imports live here: callers inject the clock, the
velocity sender, the cancel service and the few graph queries. A failed stop locks admission until the process is restarted.
"""

import math
import time

from .steering import Steering


class Trial:
    """Gate motion on a fresh HOLD heartbeat, an armed path and live sensors."""

    def __init__(self, *, clock, send, cancel, cancel_ready, count_publishers,
                 temperature, clear_segment, log=print, wall_clock=None):
        self.clock = clock
        self.send = send
        self.cancel = cancel
        self.cancel_ready = cancel_ready
        self.count_publishers = count_publishers
        self.temperature = temperature
        self.clear_segment = clear_segment
        self.log = log
        self.wall_clock = wall_clock or time.time

        self.last = {}
        self.value = {}
        self.reason_text = ''
        self.active = False
        self.ready = False
        self.armed = False
        self.checked = False
        self.press = None
        self.started = 0.
        self.steering = None
        self.previous = None
        self.stable = 0
        self.closed = False
        self.fault = ''
        self.cancel_at = None

    def fresh(self, key, seconds):
        return self.clock() - self.last.get(key, -100) < seconds

    def status_text(self):
        if self.fault:
            return self.fault
        if self.cancel_at is not None:
            return '等待规划取消回执'
        if not self.fresh('hold', .18):
            return '按钮通信中断'
        quality = self.value.get('quality')
        if not self.fresh('pose', .35) or self.stable < 6 or not self.fresh('quality', .35) or quality is None or not quality.data >= .8:
            return '等待定位稳定'
        if not self.fresh('scan', .38):
            return '等待 CAD 扫描'
        if self.active:
            return self.steering.mode + '，松手停车'
        if not self.checked:
            text = '锁定，先空按 HOLD 1 秒再松开'
            if self.fresh('goal', 12):
                text = '锁定，请先等待 %d 秒再空按 HOLD' % math.ceil(12 - self.clock() + self.last['goal'])
            return text
        if self.armed and self.fresh('goal', 12):
            return '目标已接收，确认路径后按住 HOLD'
        if not self.ready:
            return '请松开 HOLD'
        return self.reason_text + ' 请重新点目标' if self.reason_text else '空测通过，请点目标'

    def stop(self, reason):
        was = self.active
        self.active = self.armed = self.ready = False
        if not was:
            return
        self.reason_text = {
            'temperature': '温度保护',
            'pose discontinuity': '定位突跳',
            'invalid pose': '定位无效',
            'command': '无前进或转向指令',
            'new path': '路径更新',
            'goal changed': '目标已变更',
            'release': '已松手',
            'timeout': '超时或数据中断',
            'clearance or scan': '近障或扫描异常',
            'SDK error': '运控错误',
        }.get(reason, reason)
        self.log('stop', reason)
        self.value.pop('goal', None)
        if self.send(0., 0., 0.) != 0:
            self.fault = '零速下发失败，立即用独立急停，已锁定'
        elif reason == 'SDK error':
            self.fault = '运控异常，已锁定'
        self.cancel_at = self.clock()
        try:
            if self.cancel_ready():
                self.cancel()
            else:
                self.cancel_result(False)
        except Exception as exc:
            self.log('cancel error', exc)
            self.cancel_result(False)

    def cancel_result(self, success):
        if self.cancel_at is None:
            return
        if not success or self.clock() - self.cancel_at >= 1.:
            self.fault = self.fault or '取消未确认，已锁定'
        self.cancel_at = None
        if self.fault:
            self.log(self.fault)

    def shutdown(self):
        if self.closed:
            return
        self.stop('exit')
        self.closed = True

    def reset_checks(self):
        self.checked = self.armed = False
        self.press = None

    def preflight_issue(self):
        if self.stable < 6:
            return '定位未稳定'
        if not self.fresh('pose', .35):
            return '定位过期'
        if not self.fresh('quality', .35):
            return '置信度过期'
        if not self.value['quality'].data >= .8:
            return '置信度不足'
        if not self.fresh('scan', .38):
            return 'CAD 扫描过期'
        if not self.fresh('hold', .18):
            return 'HOLD 过期'
        if not self.value['hold'].data:
            return 'HOLD 未松开'
        if not self.cancel_ready():
            return '取消服务不可用'
        return None

    def _track(self, message):
        p = message.pose.pose
        q = p.orientation
        xyz = (p.position.x, p.position.y, p.position.z)
        rot = (q.x, q.y, q.z, q.w)
        if message.header.frame_id != 'map' or not all(map(math.isfinite, xyz + rot)) or not .98 < math.hypot(*rot) < 1.02:
            self.previous = None
            self.stable = 0
            self.stop('invalid pose')
            return
        rot = tuple(v / math.hypot(*rot) for v in rot)
        if self.previous is None or not self.fresh('pose', .35) or math.dist(self.previous[0], xyz) > .22 or abs(sum(a * b for a, b in zip(self.previous[1], rot))) < math.cos(math.radians(10)):
            self.stable = 0
            self.stop('pose discontinuity')
        self.previous = xyz, rot
        self.stable += 1

    def receive(self, kind, message):
        if self.closed or self.fault or self.cancel_at is not None:
            return
        if kind == 'pose':
            self._track(message)
        if kind == 'hold' and not self.fresh('hold', .18):
            self.stop('heartbeat')
            self.checked = False
            self.press = None
        if kind == 'goal' and self.active:
            self.stop('goal changed')
            return
        if kind == 'hold' and not self.checked:
            if not self.fresh('hold', .18):
                self.press = None
            if message.data:
                if self.press is not None and .45 < self.clock() - self.press < 4 and not self.fresh('goal', 12):
                    self.checked = True
                    self.log('button check OK')
                self.press = None
            elif self.ready:
                self.press = self.clock()
        if kind == 'goal' and (not self.checked or abs(self.wall_clock() - message.header.stamp.sec - message.header.stamp.nanosec * 1e-9) > 1):
            self.armed = False
            self.value.pop('goal', None)
            self.last[kind] = self.clock()
            return
        if kind == 'hold':
            if message.data:
                if self.active:
                    self.stop('release')
                    if self.fault or self.cancel_at is not None:
                        return
                self.ready = True
            elif self.ready:
                self.ready = False
                if self.checked and self.armed and self.fresh('hold', .18) and self.fresh('path', 12) and self.fresh('goal', 12) and self.fresh('cmd', .3) and self.last['cmd'] > self.last['path']:
                    self.steering = Steering()
                    self.active = True
                    self.started = self.clock()
                    self.log('hold down')
                self.armed = False
        elif kind == 'goal':
            if self.active:
                self.stop('new goal')
                return
            self.armed = False
            self.value.pop('goal', None)
            if not self.ready or not self.fresh('hold', .18) or message.header.frame_id != 'map':
                return
        elif kind == 'path':
            if self.active:
                self.stop('new path')
                return
            self.armed = False
            if not message.poses or not self.checked or 'goal' not in self.value or not self.fresh('goal', 1) or message.header.frame_id != 'map':
                return
            a = message.poses[0].pose.position
            b = message.poses[-1].pose.position
            g = self.value['goal'].pose.position
            dist = math.hypot(a.x - b.x, a.y - b.y)
            if not self.fresh('pose', .35):
                return
            pos = self.value['pose'].pose.pose.position
            self.armed = math.hypot(pos.x - a.x, pos.y - a.y) < .35 and math.isfinite(dist) and math.hypot(g.x - b.x, g.y - b.y) < .03
            if self.armed and not self.clear_segment((pos.x, pos.y), (g.x, g.y)):
                self.armed = False
                self.reason_text = '直线路径与静态障碍或未知区冲突'
            self.log('path', dist, self.armed)
        self.last[kind] = self.clock()
        self.value[kind] = message

    def tick(self):
        if self.cancel_at is not None and self.clock() - self.cancel_at >= 1.:
            self.cancel_result(False)
        if self.closed or not self.active:
            return
        try:
            temp = self.temperature()
        except OSError:
            temp = -1
        if temp is None or temp >= 85000 or temp <= 0:
            self.stop('temperature')
            return
        if self.clock() - self.started >= 6:
            self.stop('单次 6 秒到时')
            return
        if not all(self.fresh(k, t) for k, t in [('hold', .18), ('pose', .35), ('scan', .38), ('cmd', .32), ('quality', .35)]):
            self.stop('timeout')
            return
        if self.count_publishers('/lab_trial/cmd_vel_pause') != 1 or self.count_publishers('/lab_preview/cmd_vel') != 1:
            self.stop('publishers')
            return
        if not self.value['quality'].data >= .8 or not self.value['scan'].ranges or not self.cancel_ready():
            self.stop('data')
            return
        if self.stable < 6:
            self.stop('pose not stable')
            return
        scan = self.value['scan']
        if scan.header.frame_id != 'livox_frame' or len(scan.ranges) != 384 or not all(math.isfinite(r) and r > .35 for r in scan.ranges):
            self.stop('clearance or scan')
            return
        pos = self.value['pose'].pose.pose.position
        goal = self.value['goal'].pose.position
        if not self.clear_segment((pos.x, pos.y), (goal.x, goal.y)):
            self.stop('静态栅格净距不足')
            return
        m = self.value['cmd']
        x, y, w = m.linear.x, m.linear.y, m.angular.z
        output = self.steering.update(self.value['pose'].pose.pose, self.value['goal'].pose, (x, y, w), self.clock(), self.last['pose'], self.last['cmd'])
        if self.steering.turning and hasattr(self.steering, 'drift'):
            self.log(self.wall_clock(), 'pivot', round(math.degrees(self.steering.progress), 2), round(self.steering.drift, 4), round(self.steering.allowance, 4))
        if isinstance(output, str):
            self.stop(output)
            return
        if self.send(*output) != 0:
            self.stop('SDK error')
