"""Exercise the deployment's real initialization order without touching the ROS graph."""
import os
import unittest
from unittest.mock import Mock, patch


class BridgeTests(unittest.TestCase):
    def setUp(self):
        with patch.dict(os.environ, ROBONIX_CAPABILITY_ID='cad_teb'):
            try:
                import bridge
            except ModuleNotFoundError as exc:
                if exc.name in ('map_pb2', 'rclpy', 'navigation'):
                    self.skipTest('source scripts/env.sh for bridge tests')
                raise
        self.bridge = bridge.Bridge()
        self.bridge.pulse = '/missing'
        node = Mock()
        node.create_client.side_effect = lambda *_: Mock()
        with (patch.object(bridge.rclpy, 'create_node', return_value=node),
              patch.object(bridge, 'SingleThreadedExecutor'),
              patch.object(bridge.threading, 'Thread')):
            self.bridge.open()
        self.addCleanup(self.bridge.close)

    def test_locked_or_replaced_stop_panel_rejects_dispatch(self):
        import sys
        import tempfile
        from pathlib import Path
        with patch.dict(sys.modules, g1_chassis=Mock()):
            from control import nx_navigation as nx
        ctx = Mock()
        with tempfile.TemporaryDirectory() as root, patch.object(nx, 'bridge', token='valid') as proxy, \
                patch.object(nx, 'PULSE', Path(root)/'pulse'), patch.object(nx, 'REQUEST', Path(root)/'request'), \
                patch.object(nx.Navigation, 'Navigate') as dispatch:
            proxy.drive.run = ''
            handler = nx.GuardedNavigation()
            ctx.invocation_metadata.return_value = [('g1-semantic', 'valid')]
            self.assertFalse(handler.Navigate(Mock(), ctx).accepted)
            ready = nx.PULSE.with_suffix('.ready')
            ready.write_text('a'*32)
            ctx.invocation_metadata.return_value = []
            self.assertFalse(handler.Navigate(Mock(), ctx).accepted)
            self.assertFalse(nx.REQUEST.exists())
            ctx.invocation_metadata.return_value = [('g1-semantic', 'valid')]
            with patch.object(nx, 'fresh', side_effect=lambda *a, **kw: ready.write_text('b'*32)):
                self.assertFalse(handler.Navigate(Mock(), ctx).accepted)
            dispatch.assert_not_called()
            with patch.object(nx, 'fresh', return_value=True):
                handler.Navigate(Mock(), ctx)
            dispatch.assert_called_once()

    def test_laptop_requires_semantic_token_and_forwards_polygon(self):
        import bridge
        proxy = bridge.Bridge()
        proxy.token = 'session'
        proxy.pulse = None
        proxy.channel = Mock()
        proxy.clients['navigate'] = Mock()
        handler = bridge.Navigation()
        context = Mock()
        context.time_remaining.return_value = 2.
        context.invocation_metadata.return_value = []
        request = Mock()
        with patch.object(bridge, 'bridge', proxy):
            self.assertFalse(handler.Navigate(request, context).accepted)
            proxy.clients['navigate'].future.assert_not_called()
            metadata = [('g1-semantic', 'session'), ('g1-region', '[[0,0],[0,1],[1,0]]')]
            context.invocation_metadata.return_value = metadata
            handler.Navigate(request, context)
            call = proxy.clients['navigate'].future
            call.assert_called_once_with(request, timeout=2., metadata=metadata)
            context.add_callback.assert_called_once_with(call.return_value.cancel)
            context.is_active.return_value = False
            self.assertFalse(handler.Navigate(request, context).accepted)
            self.assertEqual(call.call_count, 1)

    def test_status_cancel_and_next_run(self):
        drive = self.bridge.drive
        status = self.bridge.clients['navigate/status']
        cancel = self.bridge.clients['navigate/cancel']
        drive.interlock = Mock(return_value='')
        self.assertTrue(drive.start('one', 0))
        drive.tick()
        self.assertEqual(status.call_async.call_args.args[0].run_id, 'one')
        drive.abort('STOP')
        self.assertEqual(cancel.call_async.call_args.args[0].run_id, 'one')
        self.assertTrue(drive.start('two', drive.epoch))
        drive.tick()
        self.assertEqual(status.call_async.call_args.args[0].run_id, 'two')

    def test_cancel_exception_locks_without_killing_executor(self):
        drive = self.bridge.drive
        drive.run = 'one'
        drive.cancel_client.call_async.side_effect = RuntimeError('unavailable')
        drive.tick()
        self.assertFalse(drive.run)
        self.assertEqual(drive.block_until, float('inf'))
        self.assertTrue(self.bridge.ready())

    def test_region_needs_matching_board_ack_before_motion(self):
        import navigation_pb2
        from navigation.srv import Navigate
        self.bridge.thread.is_alive.return_value = True
        pub = self.bridge.region_pub
        pub.get_subscription_count.return_value = 1
        drive = self.bridge.drive
        drive.admission = Mock(return_value='')
        drive.start = Mock(return_value=True)
        future = self.bridge.clients['navigate'].call_async.return_value
        future.add_done_callback.side_effect = lambda cb: cb(future)
        future.result.return_value = Navigate.Response(
            accepted=True, run_id='test', detail='navigation, 5 A* cells')
        from builtin_interfaces.msg import Time
        self.bridge.node.get_clock.return_value.now.return_value.to_msg.return_value = Time(sec=3)
        req = navigation_pb2.Navigate_Request()
        req.goal.header.frame_id = 'map'
        result = self.bridge.call('navigate', req, dict, '[[0,0],[1,0],[0,1]]')
        self.assertEqual(result['detail'], 'planner region mismatch')
        drive.start.assert_not_called()
        self.bridge.clients['navigate/cancel'].call_async.assert_called_once()
        future.result.return_value.detail += ' region'
        self.assertTrue(self.bridge.call('navigate', req, dict, '[[0,0],[1,0],[0,1]]')['accepted'])
        drive.start.assert_called_once()
        self.assertEqual(pub.publish.call_args.args[0].header.stamp.sec, 3)

    def test_dead_executor_rejects_before_dispatch(self):
        self.bridge.thread.is_alive.return_value = False
        self.assertFalse(self.bridge.ready())
        self.bridge.call('navigate/status', Mock(), Mock())
        self.bridge.clients['navigate/status'].call_async.assert_not_called()

    def test_cancel_stops_locally_when_remote_is_unavailable(self):
        drive = self.bridge.drive
        drive.run = 'one'
        self.bridge.clients['navigate'].service_is_ready.return_value = False
        cancel = self.bridge.clients['navigate/cancel']
        cancel.service_is_ready.return_value = False
        result = self.bridge.call('navigate/cancel', Mock(run_id='one'), dict)
        self.assertEqual(result['detail'], 'navigate/cancel unavailable')
        self.assertFalse(drive.run)
        self.assertEqual(drive.pub.publish.call_args.args[0].linear.x, 0.)
        cancel.call_async.assert_not_called()


class WirelessStopTests(unittest.TestCase):
    def test_disconnect_zeros_and_cancels_without_resume(self):
        from control.drive import Drive
        from control.nx_guard import PULSE
        node, cancel = Mock(), Mock()
        clients = {'navigate/status': Mock(), 'navigate/cancel': cancel}
        with patch.dict(os.environ, G1_NAV_TOPIC='/session/test'):
            drive = Drive(node, clients, PULSE)
        drive.run = 'old'
        with patch('control.drive.fresh', return_value=False):
            drive.tick()
        cmd = drive.pub.publish.call_args.args[0]
        self.assertEqual((cmd.linear.x, cmd.linear.y, cmd.angular.z), (0., 0., 0.))
        self.assertEqual(cancel.call_async.call_args.args[0].run_id, 'old')
        with patch('control.drive.fresh', return_value=True):
            drive.tick()
        self.assertFalse(drive.run)
        self.assertIn('heartbeat', drive.failed['old'])
        clients['navigate/status'].call_async.assert_not_called()
