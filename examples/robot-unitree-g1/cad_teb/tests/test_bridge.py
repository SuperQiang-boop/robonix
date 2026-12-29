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
