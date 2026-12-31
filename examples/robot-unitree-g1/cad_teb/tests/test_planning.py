import json
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from control.planning import Approach, Timing

try:
    from control.drive import Drive, command
except ModuleNotFoundError as exc:
    if exc.name not in ('geometry_msgs', 'navigation', 'rclpy'):
        raise
    Drive = None


def pose(x):
    return SimpleNamespace(position=SimpleNamespace(x=x, y=0.),
                           orientation=SimpleNamespace(x=0., y=0., z=0., w=1.))


class Planning(unittest.TestCase):
    def test_small_commands_detect_stall(self):
        cmd = (.025, 0., -.179)
        a = Approach(pose(0), pose(1.42), Mock())
        for t in (0., 1., 1.9):
            self.assertEqual(a.update(pose(0), [2.]*384, cmd, t, t, t), cmd)
        self.assertEqual(a.update(pose(.004), [2.]*384, cmd, 2., 2., 2.), 'TEB 小速度未起步')

    def test_small_commands_preserve_progress_and_final_approach(self):
        cmd = (.025, 0., 0.)
        for goal, step in ((1.42, .025), (.32, 0.)):
            a = Approach(pose(0), pose(goal), Mock())
            for t in range(5):
                self.assertEqual(a.update(pose(step*t), [2.]*384, cmd, t, t, t), cmd)
            self.assertIsNone(a.replan_at)

    def test_timing(self):
        stats = Timing()
        for t in (1., 1.25, 2.):
            stats.output(t)
        for t in (25., 75.):
            stats.optimization(f'TEB optimization: total={t}ms')
        self.assertIn('hz=2.00 max_gap_ms=750.0 optimization_samples=2 mean_ms=50.0 max_ms=75.0', stats.report())

    @unittest.skipIf(Drive is None, 'requires ROS interfaces')
    def test_region_confirmation_across_former_deadline(self):
        from preview import Preview, TEB, Twist

        node = Mock(state='RUNNING', pending=None, live=True, retry_at=None, started=0., report_at=34.65,
                    log_at=0., run_id='test', path_outputs=2, data={})
        node.count_publishers.return_value = 1
        node.drive.side_effect = lambda *args: Preview.drive(node, *args)
        odom = Mock()
        odom.pose.pose = pose(0.)
        node.approach = Approach(pose(0.), pose(.15), Mock(),
                                 region=[(-.1, -.1), (.2, -.1), (.2, .1), (-.1, .1)])
        cmd = Twist()
        cmd.linear.x = .2
        for t in (34.65, 34.85, 35.05, 35.16):
            node.data['/baselink2map'] = (t, odom)
            node.data['/cad_scan_fusion'] = (t, Mock(ranges=[2.]*384))
            node.data[TEB+'cmd_vel'] = (t, cmd)
            with patch('preview.time.monotonic', return_value=t), patch('preview.FilePath.read_text', return_value='49000'):
                Preview.monitor(node)
            if t < 35.16:
                node.finish.assert_not_called()
                self.assertEqual(json.loads(node.detail)['velocity'], [0., 0., 0.])
        node.finish.assert_called_once_with('已到达', 'SUCCEEDED')

    @unittest.skipIf(Drive is None, 'requires ROS interfaces')
    def test_preview_still_times_out(self):
        from preview import Preview

        node = Mock(state='RUNNING', pending=None, live=False, started=0., report_at=10.)
        with patch('preview.time.monotonic', return_value=10.1):
            Preview.monitor(node)
        node.finish.assert_called_once_with('navigation timeout after 10.10 s')

    def test_pose_confirmation(self):
        a = Approach(pose(0.), pose(.1), Mock())
        def update(t):
            return a.update(pose(0.), [2.]*384, (0.,0.,0.), t, t, 0.)
        self.assertEqual(update(0.), (0.,0.,0.))
        self.assertEqual(update(.4), (0.,0.,0.))
        self.assertEqual(update(.5), '已到达')

    def test_detour_and_projected_obstacle(self):
        import numpy as np
        from grid_plan import Grid

        free = np.ones((30, 30), bool)
        free[10:21, 11] = False
        grid = Grid(free, (-.525, -.775), .05, 0.)
        start, dest = (0., 0.), (.8, 0.)
        route = [start] + grid.plan(start, dest)[1:-1] + [dest]
        self.assertFalse(grid.clear_segment(start, dest))
        with self.assertRaises(ValueError):
            Approach(pose(0.), pose(.8), grid, [start, dest])
        a = Approach(pose(0.), pose(.8), grid, route)
        out = a.update(pose(0.), [2.]*384, (.2, 0., 0.), 0., 0., 0.)
        self.assertEqual(out[:2], (0., 0.))
        self.assertEqual(abs(out[2]), .60)
        for xy in route:
            aim, _, _ = a.lookahead(xy)
            self.assertTrue(grid.clear_segment(xy, aim))
        self.assertIsNone(a.lookahead(start))

        grid.open[:] = True
        grid.open[16, 11] = False
        a = Approach(pose(0.), pose(.8), grid, [start, dest])
        self.assertIn('static corridor blocked: projected segment',
                      a.update(pose(0.), [2.]*384, (.2, .15, 0.), 0., 0., 0.))

    def test_region_two_turns_right_before_moving(self):
        import math
        from pathlib import Path
        from grid_plan import Grid, PLANNING_RADIUS_M

        path = Path(__file__).resolve().parents[2] / 'pcb_map/grids_2d/5l_lab/map.yaml'
        grid = Grid.load(path, PLANNING_RADIUS_M)
        xy, dest = (-5.85958, 2.70854), (-6.675, 2.425)
        start, goal = pose(xy[0]), pose(dest[0])
        start.position.y, goal.position.y = xy[1], dest[1]
        start.orientation.z = math.sin(-2.35541 / 2)
        start.orientation.w = math.cos(-2.35541 / 2)
        route = [xy] + grid.plan(xy, dest)[1:-1] + [dest]
        a = Approach(start, goal, grid, route)
        for t in (0., .31, .99):
            out = a.update(start, [2.]*384, (.2, 0., -.25), t, t, 0.)
            self.assertEqual(out[:2], (0., 0.))
            self.assertAlmostEqual(out[2], -.53267, places=4)

    def test_side_sway_during_progress_and_true_retreat(self):
        route = [(i*.05, 0.) for i in range(25)]
        a = Approach(pose(0.), pose(1.2), Mock(), route)
        def step(x, y, t):
            p = pose(x)
            p.position.y = y
            return a.update(p, [2.]*384, (.2, 0., 0.), t, t, t)
        self.assertGreater(step(0., 0., 0.)[0], 0.)
        self.assertGreater(step(.01, .11, .1)[0], 0.)
        self.assertGreater(step(.02, .12, .5)[0], 0.)
        self.assertEqual(step(-.10, .1, .6), (0., 0., 0.))
        self.assertEqual(step(-.10, .1, 1.), '距离持续增加，已取消')

    def test_pivot_across_old_route_limit_waits_for_replan(self):
        import math
        goal = pose(0.)
        goal.position.y = 1.
        a = Approach(pose(0.), goal, Mock())
        for i in range(9):
            p = pose(min(.4, i * .1))
            h = math.radians(i * 14)
            p.orientation.z, p.orientation.w = math.sin(h/2), math.cos(h/2)
            out = a.update(p, [2.]*384, (.2, 0., .1), i, i, i)
            self.assertEqual(out[:2], (0., 0.))
            if i < 8:
                self.assertTrue(.30 <= out[2] <= .60)
            else:
                self.assertEqual(out[2], 0.)
        self.assertEqual(a.replan_at, 8.25)
        self.assertEqual(a.update(p, [2.]*384, (.2, 0., 0.), 8.3, 8.3, 8.), (0., 0., 0.))
        self.assertEqual(a.update(p, [.4]*384, (.2, 0., 0.), 8.4, 8.4, 8.), 'scan clearance')

    def test_offset_requests_new_route_without_aborting(self):
        a = Approach(pose(0.), pose(1.), Mock())
        for i in (1, 2):
            p = pose(0.)
            p.position.y = .18*i
            out = a.update(p, [2.]*384, (.2, 0., 0.), i, i, i)
        self.assertEqual(out, (0., 0., 0.))
        self.assertEqual(a.replan_at, 2.25)
        a.grid.clear_segment.return_value = False
        self.assertIn('measured segment', a.update(p, [2.]*384, (.2, 0., 0.), 3., 3., 3.))

    def test_region_requires_continuous_inside_without_final_yaw(self):
        import math
        goal = pose(-5.875)
        goal.position.y = 2.575
        goal.orientation.z, goal.orientation.w = math.sin(.5), math.cos(.5)
        polygon = [(-6.079, 2.658), (-5.936, 2.364), (-5.679, 2.485), (-5.868, 2.787)]
        p = pose(-6.08)
        p.position.y = 2.51
        a = Approach(p, goal, Mock(), region=polygon)
        def update(x, t):
            q = pose(x)
            q.position.y = 2.51
            q.orientation.z, q.orientation.w = math.sin(.16), math.cos(.16)
            return a.update(q, [1.]*384, (.15, 0., 0.), t, t, t)
        for x in (-6.08, -6.05):
            self.assertGreater(update(x, 0.)[0], 0.)
            self.assertIn('inside=False', a.diagnostic)
        self.assertEqual(update(-5.97, .1), (0., 0., 0.))
        self.assertEqual(update(-5.97, .3), (0., 0., 0.))
        self.assertEqual(update(-5.97, .5), (0., 0., 0.))
        self.assertEqual(update(-5.97, .61), '已到达')
        self.assertIn('inside=True', a.diagnostic)
        self.assertIn('goal_error_deg=', a.diagnostic)
        self.assertEqual(update(-6.05, .7), (0., 0., 0.))
        self.assertIsNotNone(a.replan_at)

    def test_region_one_boundary_does_not_require_center_or_last_segment(self):
        polygon = [(-7.037, 1.831), (-6.595, 1.510), (-6.395, 1.972),
                   (-6.897, 2.213), (-7.077, 1.871)]
        goal = pose(-6.725)
        goal.position.y = 1.875
        start = pose(-6.504)
        start.position.y = 1.734
        a = Approach(start, goal, Mock(), region=polygon)
        a.lookahead = Mock(side_effect=AssertionError('must stop on entry'))
        def update(t, x, y, r=2.):
            p = pose(x)
            p.position.y = y
            return a.update(p, [r]*384, (.2, 0., .1), t, t, t)
        zero = (0., 0., 0.)
        self.assertEqual(update(0., -6.504, 1.734), zero)
        self.assertEqual(update(.25, -6.495, 1.766), zero)
        self.assertEqual(update(.51, -6.485, 1.763), zero)
        self.assertIsNone(a.settled)
        self.assertEqual(update(.60, -6.492, 1.761), zero)
        self.assertIsNone(a.replan_at)
        self.assertEqual(update(1.2, -6.492, 1.761), zero)
        self.assertEqual(update(1.45, -6.492, 1.761), zero)
        self.assertEqual(update(1.71, -6.492, 1.761), '已到达')
        self.assertEqual(update(1.8, -6.492, 1.761, .38), 'scan clearance')

    def test_small_overshoot_is_bounded_and_stops_first(self):
        import math
        for count in (0, 1, 2):
            p = pose(0.)
            p.orientation.z, p.orientation.w = math.sin(.16), math.cos(.16)
            a = Approach(p, pose(.3), Mock())
            a.corrections = count
            self.assertEqual(a.update(p, [1.]*384, (.1, 0., 0.), 0., 0., 0.), (0., 0., -.30))
            for i, h in enumerate((.10, -.18), 1):
                q = pose(.02)
                q.orientation.z, q.orientation.w = math.sin(h/2), math.cos(h/2)
                q.position.y = .05 if i == 1 else -.02
                result = a.update(q, [1.]*384, (.1, 0., 0.), i, i, i)
            if count == 2:
                self.assertEqual(result, '已越过目标方向')
            else:
                self.assertEqual(result, (0., 0., 0.))
                self.assertEqual(a.corrections, count+1)
                self.assertEqual(a.replan_at, 2.25)

    def test_auto_limits_taper_and_full_projection(self):
        def run(distance, cmd):
            a = Approach(pose(0.), pose(distance), Mock())
            return a.update(pose(0.), [2.]*384, cmd, 0., 0., 0.)
        for distance, limit in ((1., .50), (.60, .375), (.40, .25)):
            self.assertAlmostEqual(run(distance, (1., 0., 0.))[0], limit)
        self.assertEqual(run(1., (.4, .3, .5)), (.4, .3, .5))
        self.assertAlmostEqual(run(1., (.1, .4, 0.))[1], .30)
        self.assertAlmostEqual(run(.35, (.1, .4, 0.))[1], .15)
        grid = Mock()
        a = Approach(pose(0.), pose(1.), grid)
        grid.clear_segment.side_effect = lambda start, end: not (.39 < end[0] < .48)
        self.assertIn('projected segment', a.update(pose(0.), [2.]*384, (.5,0.,0.), 0.,0.,0.))

    def test_no_stale_forward(self):
        a = Approach(pose(0.), pose(1.), Mock())
        def update(t):
            return a.update(pose(0.), [2.]*384, (.2,0.,0.), t, t, 0.)
        self.assertEqual(update(.2)[0], .2)
        self.assertEqual(update(.35)[0], .2)
        self.assertEqual(update(.999), (.2, 0., 0.))
        self.assertEqual(update(1.), 'TEB output stale')
        self.assertEqual(update(1.01), 'TEB output stale')
        self.assertEqual(a.update(pose(.3), [2.]*384, (.2,0.,0.), .1,.1,.1), 'pose discontinuity')


@unittest.skipIf(Drive is None, 'source scripts/env.sh for ROS tests')
class Interlock(unittest.TestCase):
    def running(self):
        from preview import Preview
        node = Mock(state='RUNNING', pending=None, live=True, run_id='r', retry_at=None, retries=0)
        odom = Mock()
        odom.pose.pose = pose(.02)
        node.data = {'/baselink2map': (0., odom), '/cad_scan_fusion': (0., Mock(ranges=[2.]*384))}
        node.approach = Approach(pose(0.), pose(1.), Mock())
        node.valid.return_value = True
        node.stop.call_async.return_value.done.return_value = True
        node.stop.call_async.return_value.result.return_value.success = True
        node.finish.side_effect = lambda *args: Preview.finish(node, *args)
        node.replan.side_effect = lambda: Preview.replan(node)
        return node

    def test_three_retries_share_one_run_and_require_stop_ack(self):
        from preview import Preview
        node = self.running()
        with patch('preview.time.monotonic') as clock:
            for i, reason in enumerate(('TEB 小速度未起步', 'no TEB output', 'TEB output stale')):
                clock.return_value = float(i)
                node.finish(reason)
                self.assertIn(f'{i+1}/3', node.detail)
                Preview.monitor(node)
                self.assertEqual(node.plan.call_count, i)
                clock.return_value += .65
                Preview.monitor(node)
                self.assertEqual(node.plan.call_count, i+1)
                self.assertEqual(node.run_id, 'r')
                self.assertEqual(node.state, 'RUNNING')
            node.finish('no path')
            Preview.monitor(node)
            self.assertEqual(node.state, 'FAILED')
            self.assertIn('no path', node.detail)
            self.assertEqual(node.plan.call_count, 3)

    def test_retry_cancel_before_or_after_ack(self):
        from preview import Preview
        for ack in (False, True):
            node = self.running()
            node.finish('no TEB output')
            if ack:
                Preview.monitor(node)
            self.assertTrue(Preview.cancel(node, Mock(run_id='r'), Mock()).accepted)
            Preview.monitor(node)
            self.assertEqual(node.state, 'CANCELED')
            node.stop.call_async.assert_called_once()
            node.plan.assert_not_called()

    def test_retry_fails_closed(self):
        from preview import Preview
        for failure in ('scan', 'localization', 'ack', 'STOP heartbeat expired', 'turning'):
            node = self.running()
            node.approach.steering.turning = failure == 'turning'
            node.finish(failure if failure.startswith('STOP') else 'TEB output stale')
            if failure == 'scan':
                node.data['/cad_scan_fusion'][1].ranges[0] = .3
            elif failure == 'localization':
                node.valid.return_value = False
            elif failure == 'ack':
                node.pending.result.return_value.success = False
            Preview.monitor(node)
            Preview.monitor(node)
            self.assertEqual(node.state, 'FAILED', failure)
            node.plan.assert_not_called()

    def test_replan_replaces_path_and_discards_old_twist(self):
        from geometry_msgs.msg import Pose, Twist
        from nav_msgs.msg import Odometry
        from builtin_interfaces.msg import Time
        from preview import Preview, TEB
        odom, goal = Odometry(), Pose()
        odom.pose.pose.position.x = .4
        goal.position.x = 1.
        node = Mock(data={'/baselink2map': (3., odom), TEB+'cmd_vel': (2., Twist())})
        node.get_clock.return_value.now.return_value.to_msg.return_value = Time()
        node.grid.plan.return_value = [(.4, 0.), (.65, 0.), (1., 0.)]
        self.assertEqual(Preview.plan(node, goal), 3)
        node.grid.plan.assert_called_once_with((.4, 0.), (1., 0.))
        self.assertEqual(node.path.publish.call_args.args[0].poses[0].pose.position.x, .4)
        self.assertNotIn(TEB+'cmd_vel', node.data)
        self.assertEqual(node.path_outputs, 0)
        node.grid.plan.side_effect = ValueError('no path')
        with self.assertRaisesRegex(ValueError, 'no path'):
            Preview.plan(node, goal)
        node.path.publish.assert_called_once()

    def test_turn_feedback_log(self):
        from nav_msgs.msg import Odometry
        d = Drive(Mock(), {'navigate/cancel': Mock(), 'navigate/status': Mock()}, '/missing')
        msg = Odometry()
        msg.twist.twist.angular.z = -.12
        d.odom(msg)
        d.report('原地右转', 0., 0., -.30, d.feedback)
        log = d.node.get_logger().info.call_args.args[0]
        self.assertIn('mode=原地右转 cmd=(0.000,0.000,-0.300)', log)
        self.assertIn('odom=(0.000,0.000,-0.120)', log)

    def test_command(self):
        data = dict(run='a', velocity=[.12, 0., .1], age=.1, stamp=10.)
        self.assertEqual(command(data,'a',10.05)[0], .12)
        for v in ([.5, 0., 0.], [.4, .3, .5], [0., 0., -.6]):
            self.assertEqual(tuple(command(dict(data, velocity=v),'a',10.05)), tuple(v))
        for change in (dict(run='b'), dict(stamp=9.), dict(velocity=[.51,0.,0.]),
                       dict(velocity=[0.,.31,0.]), dict(velocity=[0.,0.,.61]),
                       dict(velocity=[.5,.1,0.])):
            with self.assertRaises(ValueError):
                command(dict(data, **change), 'a', 10.05)
        self.assertEqual(command(dict(data, age=.94), 'a', 10.05)[0], .12)
        self.assertEqual(command(dict(data, age=.96), 'a', 10.05)[0], 0.)
        self.assertEqual(command(dict(data, age=1.), 'a', 10.)[0], 0.)

    def test_laptop_and_legacy_onboard_limits(self):
        from control.nx_guard import PULSE
        for proxy, scale in [('1', 1.), ('0', .5)]:
            with patch.dict('os.environ', G1_LAPTOP_PROXY=proxy, G1_NAV_TOPIC='/test'):
                d = Drive(Mock(), {'navigate/status': Mock(), 'navigate/cancel': Mock()}, PULSE)
            d.interlock = Mock(return_value='')
            self.assertTrue(d.start('a', 0))
            d.tick()
            for velocity in ((.5, 0., 0.), (.4, .3, 0.), (0., 0., -.6)):
                reply = d.future.result.return_value
                reply.state = 'RUNNING'
                reply.detail = json.dumps(dict(run='a', velocity=velocity, age=.1, stamp=10.))
                with patch('control.drive.time.time', return_value=10.01):
                    d.tick()
                cmd = d.pub.publish.call_args.args[0]
                self.assertEqual((cmd.linear.x, cmd.linear.y, cmd.angular.z),
                                 tuple(v * scale for v in velocity))

    def test_timeout_pause_and_resume(self):
        from unittest.mock import patch
        d = Drive(Mock(), {'navigate/status': Mock(), 'navigate/cancel': Mock()}, '/missing')
        d.interlock = Mock(return_value='')
        self.assertTrue(d.start('a', 0))
        d.tick()
        for age, velocity in ((1.01, 0.), (.6, .2), (.1, .2)):
            reply = d.future.result.return_value
            reply.state = 'RUNNING'
            reply.detail = json.dumps(dict(run='a', velocity=[.2,0.,0.], age=age, stamp=10.))
            with patch('control.drive.time.time', return_value=10.01):
                d.tick()
            self.assertEqual(d.pub.publish.call_args.args[0].linear.x, velocity)
            self.assertEqual(d.run, 'a')
        entries = [call.args[0] for call in d.node.get_logger().info.call_args_list]
        self.assertTrue(any('zero=TEB age' in entry for entry in entries))
        self.assertIn('cmd=(0.200,0.000,0.000)', entries[-1])

    def test_late_scan_stops_output_and_obstacle_aborts(self):
        d = Drive(Mock(), {'navigate/cancel':Mock(), 'navigate/status':Mock()}, '/missing')
        d.run = 'a'
        import time
        d.scan = time.monotonic()
        from sensor_msgs.msg import LaserScan
        import math
        scan = LaserScan(angle_min=-math.pi, angle_increment=math.pi/192, ranges=[1.]*384)
        scan.header.frame_id = 'livox_frame'
        scan.header.stamp.sec = 10
        d.markers = Mock()
        from unittest.mock import patch
        with patch('control.drive.time.time', return_value=10.41):
            d.obstacle(scan)
            self.assertTrue(d.late)
            self.assertEqual(d.pub.publish.call_args.args[0].linear.x, 0.)
            d.markers.publish.assert_not_called()
            scan.ranges[3] = .45
            scan.ranges[288] = .391
            d.obstacle(scan)
            self.assertFalse(d.run)
            self.assertEqual(d.pub.publish.call_args.args[0].linear.x, 0.)
            dot, label = d.markers.publish.call_args.args[0].markers
            self.assertEqual(dot.header, scan.header)
            self.assertAlmostEqual(dot.pose.position.x, 0., places=6)
            self.assertAlmostEqual(dot.pose.position.y, .391, places=6)
            self.assertEqual(label.text, 'STOP 0.391 m')
            self.assertEqual(label.lifetime.sec, 15)

    def test_admission_waits_only_for_late_scan(self):
        from unittest.mock import patch
        d = Drive(Mock(), {'navigate/cancel':Mock(), 'navigate/status':Mock()}, '/missing')
        d.interlock = Mock(side_effect=['late scan', '', 'STOP panel unavailable'])
        with patch('control.drive.time.sleep') as sleep:
            self.assertEqual(d.admission(0), '')
            self.assertEqual(d.admission(0), 'STOP panel unavailable')
            sleep.assert_called_once()
        d.interlock = Mock(return_value='late scan')
        with patch('control.drive.time.sleep', side_effect=lambda _: d.abort('STOP')):
            self.assertIn('changed', d.admission(0))
        with patch('control.drive.time.monotonic', side_effect=[1.,1.26]):
            self.assertEqual(d.admission(d.epoch), 'late scan')

    def test_extra_wait_is_zero_only(self):
        from unittest.mock import patch
        d = Drive(Mock(), {'navigate/cancel':Mock(), 'navigate/status':Mock()}, '/missing')
        d.pulse = Mock()
        d.pulse.stat.return_value.st_mtime = 10.
        d.pub.get_subscription_count.return_value = d.node.count_publishers.return_value = 1
        d.scan, d.feedback, d.late = 9.6, 10., True
        d.run = 'a'
        d.last = d.started = 10.
        d.future = Mock()
        d.future.result.return_value = SimpleNamespace(known=True, state='RUNNING',
            detail=json.dumps(dict(run='a', velocity=[.2,0.,0.], stamp=10., age=.01)))
        with patch('control.drive.time.monotonic', return_value=10.), patch('control.drive.time.time', return_value=10.):
            self.assertFalse(d.ready())
            d.tick()
            self.assertEqual(d.run, 'a')
            self.assertEqual(d.pub.publish.call_args.args[0].linear.x, 0.)
            d.scan = 9.49
            d.tick()
            self.assertEqual(d.failed['a'], 'fresh scan timeout')

    def test_stop(self):
        for manual in (False, True):
            node = Mock()
            d = Drive(node, {'navigate/cancel':Mock(), 'navigate/status':Mock()}, '/missing')
            d.run = 'a'
            if manual:
                from geometry_msgs.msg import Twist
                m = Twist()
                m.linear.x = .1
                d.manual(m)
            else:
                d.tick()
            self.assertFalse(d.run)
            self.assertIn('a', d.failed)
            self.assertEqual(d.pub.publish.call_args.args[0].linear.x, 0.)
            d.cancel_client.call_async.assert_called_once()

    def test_preview_requires_stop_ack_and_distinguishes_arrival(self):
        from unittest.mock import patch
        from geometry_msgs.msg import Twist
        from preview import Preview, TEB
        node = Mock(state='RUNNING', live=False, pending=None, started=0., report_at=5.)
        node.valid.return_value = True
        node.stats = Timing()
        for i in range(10):
            node.stats.output(.5 * i)
        node.data = {TEB+'cmd_vel': (4.5, Twist())}
        node.finish.side_effect = lambda *args: Preview.finish(node, *args)
        with patch('preview.time.monotonic', return_value=5.1):
            Preview.monitor(node)
            self.assertEqual(node.state, 'RUNNING')
            node.pending.done.return_value = True
            node.pending.result.return_value.success = True
            Preview.monitor(node)
            self.assertEqual(node.state, 'SUCCEEDED')
            self.assertIn('预览成功', node.detail)
            self.assertNotIn('已到达', node.detail)
        node.state = 'RUNNING'
        with patch('preview.time.monotonic', return_value=5.51):
            Preview.monitor(node)
            self.assertEqual(node.terminal, 'FAILED')
            self.assertEqual(node.detail, 'TEB output stale')
