import json
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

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
    def test_timing(self):
        stats = Timing()
        for t in (1., 1.25, 2.):
            stats.output(t)
        for t in (25., 75.):
            stats.optimization(f'TEB optimization: total={t}ms')
        self.assertIn('hz=2.00 max_gap_ms=750.0 optimization_samples=2 mean_ms=50.0 max_ms=75.0', stats.report())

    def test_pose_confirmation(self):
        a = Approach(pose(0.), pose(.1), Mock())
        def update(t):
            return a.update(pose(0.), [2.]*384, (0.,0.,0.), t, t, 0.)
        self.assertEqual(update(0.), (0.,0.,0.))
        self.assertEqual(update(.4), (0.,0.,0.))
        self.assertEqual(update(.5), '已到达')

    def test_no_stale_forward(self):
        a = Approach(pose(0.), pose(1.), Mock())
        def update(t):
            return a.update(pose(0.), [2.]*384, (.2,0.,0.), t, t, 0.)
        self.assertEqual(update(.2)[0], .2)
        self.assertEqual(update(.35)[0], 0.)
        self.assertEqual(update(.51), (0., 0., 0.))
        self.assertEqual(update(1.), (0., 0., 0.))
        self.assertEqual(update(1.01), 'TEB output stale')
        self.assertEqual(a.update(pose(.3), [2.]*384, (.2,0.,0.), .1,.1,.1), 'pose discontinuity')


@unittest.skipIf(Drive is None, 'source scripts/env.sh for ROS tests')
class Interlock(unittest.TestCase):
    def test_command(self):
        data = dict(run='a', velocity=[.12, 0., .1], age=.1, stamp=10.)
        self.assertEqual(command(data,'a',10.05)[0], .12)
        for change in (dict(run='b'), dict(stamp=9.), dict(velocity=[.5,0.,0.])):
            with self.assertRaises(ValueError):
                command(dict(data, **change), 'a', 10.05)
        self.assertEqual(command(dict(data, age=.29), 'a', 10.05)[0], 0.)

    def test_timeout_pause_and_resume(self):
        from unittest.mock import patch
        d = Drive(Mock(), {'navigate/status': Mock(), 'navigate/cancel': Mock()}, '/missing')
        d.interlock = Mock(return_value='')
        self.assertTrue(d.start('a', 0))
        d.tick()
        for age, velocity in ((.6, 0.), (.1, .2)):
            reply = d.future.result.return_value
            reply.state = 'RUNNING'
            reply.detail = json.dumps(dict(run='a', velocity=[.2,0.,0.], age=age, stamp=10.))
            with patch('control.drive.time.time', return_value=10.01):
                d.tick()
            self.assertEqual(d.pub.publish.call_args.args[0].linear.x, velocity)
            self.assertEqual(d.run, 'a')
        self.assertIn('zero=TEB age', d.node.get_logger().info.call_args.args[0])

    def test_late_scan_stops_output_and_obstacle_aborts(self):
        d = Drive(Mock(), {'navigate/cancel':Mock(), 'navigate/status':Mock()}, '/missing')
        d.run = 'a'
        import time
        d.scan = time.monotonic()
        scan = SimpleNamespace(header=SimpleNamespace(frame_id='livox_frame',
                               stamp=SimpleNamespace(sec=10, nanosec=0)), ranges=[1.]*384)
        from unittest.mock import patch
        with patch('control.drive.time.time', return_value=10.41):
            d.obstacle(scan)
            self.assertTrue(d.late)
            self.assertEqual(d.pub.publish.call_args.args[0].linear.x, 0.)
            scan.ranges[3] = .4
            d.obstacle(scan)
            self.assertFalse(d.run)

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
