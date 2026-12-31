import socket
import struct
import time
import unittest
from unittest.mock import patch

import nx_link


class WirelessSession(unittest.TestCase):
    def test_timeout_closes_sdk_peer(self):
        peer, sdk = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        with sdk:
            state = bytearray(76)
            state[:2] = bytes([3, 1])
            struct.pack_into('<Q', state, 24, time.monotonic_ns())
            sdk.send(state)
            command = nx_link.COMMAND.pack(1, 0, 1000, 0, 0, bytes(10))
            with patch.object(nx_link.secrets, 'token_hex', return_value='n'), \
                 patch.object(nx_link, 'write'), patch.object(nx_link, 'read', side_effect=[
                     ['n', command.hex(), ''], TimeoutError()]):
                with self.assertRaises(TimeoutError):
                    nx_link.serve(peer, 0, 1, True)
            self.assertEqual(sdk.recv(128), command)
            self.assertEqual(sdk.recv(128), b'')

    def test_limits(self):
        for x, y, yaw in [(2501, 0, 0), (0, -1501, 0), (0, 0, 3001)]:
            with self.assertRaises(ValueError):
                nx_link.validate(nx_link.COMMAND.pack(1, 0, x, y, yaw, bytes(10)))

    def test_stale_or_disabled_session_rejects_actions(self):
        for live, echo in [(False, 'n'), (True, 'old')]:
            peer, sdk = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
            with sdk, patch.object(nx_link.secrets, 'token_hex', return_value='n'), \
                 patch.object(nx_link, 'write'), patch.object(nx_link, 'read', return_value=[echo, '', 'test']), \
                 patch.object(nx_link.subprocess, 'Popen') as launch:
                with self.assertRaises((RuntimeError, TimeoutError)):
                    nx_link.serve(peer, 0, 1, live)
                launch.assert_not_called()
                self.assertEqual(sdk.recv(128), b'')

    def test_delayed_feedback_is_never_forwarded(self):
        from unittest.mock import MagicMock
        import os

        for moving in (False, True):
            adapter = MagicMock()
            cmd = nx_link.COMMAND.pack(1, 0, 1000, 0, 0, bytes(10))
            adapter.recv.side_effect = ([cmd] if moving else []) + [BlockingIOError()] * 2
            state = bytearray(76)
            state[:2] = bytes([3, 1])
            struct.pack_into('<Q', state, 16, 1_000_000_000)
            frames = [['a', [state.hex()], None], ['b', [state.hex()], None], EOFError()]
            with patch.dict(os.environ, G1_WIFI_SSH='test', NX_HOST='test'), \
                 patch.object(nx_link.subprocess, 'Popen'), patch.object(nx_link, 'write') as write, \
                 patch.object(nx_link, 'read', side_effect=frames), \
                 patch.object(nx_link.time, 'time_ns', side_effect=[1_010_000_000, 1_220_000_000]), \
                 patch.object(nx_link.select, 'select', return_value=([], [], [])):
                with self.assertRaises(TimeoutError if moving else EOFError):
                    nx_link.exchange(adapter, MagicMock(), True)
                self.assertEqual(adapter.send.call_count, 1)
                self.assertEqual(write.call_count, 1 if moving else 2)
