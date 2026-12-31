"""Serve the existing navigation contracts on NX loopback without booting Atlas."""
import os
import secrets
import signal
import subprocess
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import grpc
import navigation_pb2
import rclpy
from g1_chassis import main as chassis
from bridge import Navigation, bridge, contracts
from control.nx_guard import PULSE, REQUEST, fresh
from control.steering import AUTO_LINEAR, AUTO_LATERAL, AUTO_PIVOT


def panel_session():
    try:
        return PULSE.with_suffix('.ready').read_text()
    except FileNotFoundError:
        return ''


class GuardedNavigation(Navigation):
    """Hold the link check across goal dispatch and until the drive has stopped."""

    def __init__(self):
        self.dispatch = threading.Lock()

    def Navigate(self, request, context):
        if not bridge.token or dict(context.invocation_metadata()).get('g1-semantic') != bridge.token:
            return navigation_pb2.Navigate_Response(detail='use explicit semantic navigation only')
        if not self.dispatch.acquire(blocking=False):
            return navigation_pb2.Navigate_Response(detail='navigation dispatch busy')
        try:
            if bridge.drive.run:
                return navigation_pb2.Navigate_Response(detail='active task')
            # Do not let a newly opened STOP panel authorize an older goal.
            session = panel_session()
            if len(session) != 32:
                return navigation_pb2.Navigate_Response(detail='STOP panel unavailable')
            start = time.monotonic()
            REQUEST.touch()
            while context.is_active() and time.monotonic()-start < .4:
                if fresh(PULSE, since=start):
                    if panel_session() != session:
                        break
                    return super().Navigate(request, context)
                time.sleep(.01)
            return navigation_pb2.Navigate_Response(detail='STOP link unavailable, goal rejected')
        finally:
            self.dispatch.release()

    def release_if_idle(self):
        if self.dispatch.acquire(blocking=False):
            try:
                if not bridge.drive.run:
                    REQUEST.unlink(missing_ok=True)
            finally:
                self.dispatch.release()


def main():
    live = os.environ['G1_ONBOARD_CHECK'] == '0'
    if live:
        bridge.token = input().strip()
        if len(bridge.token) != 48 or os.getenv('G1_NX_CONFIRM') != 'AUTO':
            raise RuntimeError('missing navigation authorization')
        os.environ['G1_NAV_TOPIC'] = '/g1_manual/session_' + secrets.token_hex(12) + '/limited_twist'
    bridge.pulse = str(PULSE) if live else None
    config = dict(network_interface='eth0', allow_motion=live, max_linear_x_mps=AUTO_LINEAR,
                  max_linear_y_mps=AUTO_LATERAL, max_angular_z_rps=AUTO_PIVOT, publish_odom_tf=False,
                  odom_topic='/g1_standby/odom', twist_in_topic=os.getenv('G1_NAV_TOPIC', '/g1_standby/disabled'))
    os.mkdir('/tmp/g1-core', 0o700)
    socket = os.environ['G1_IPC_SOCKET'] = '/tmp/g1-core/sdk.sock'
    daemon = chassis._daemon_argv(socket, config)
    daemon[0] = '/sdk/g1_chassis/g1_loco_daemon'
    stop = threading.Event()
    rclpy.init()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    server = grpc.server(ThreadPoolExecutor(max_workers=4))
    try:
        sdk = subprocess.Popen(daemon, env=dict(os.environ, LD_LIBRARY_PATH='/dds'), start_new_session=True)
        chassis._processes.append(sdk)
        for _ in range(60):
            if sdk.poll() is not None:
                raise RuntimeError('SDK exited')
            if chassis._daemon_listening(sdk.pid, socket):
                break
            time.sleep(.05)
        else:
            raise RuntimeError('SDK startup timeout')
        adapter = subprocess.Popen(chassis._adapter_argv(config), start_new_session=True)
        chassis._processes.append(adapter)
        bridge.open()
        handler = GuardedNavigation() if live else Navigation()
        contracts.add_RobonixServiceNavigationNavigateServicer_to_server(handler, server)
        contracts.add_RobonixServiceNavigationNavigateStatusServicer_to_server(handler, server)
        contracts.add_RobonixServiceNavigationNavigateCancelServicer_to_server(handler, server)
        server.add_insecure_port('127.0.0.1:50189')
        server.start()
        print('NX navigation ready', flush=True)
        while not stop.wait(.05):
            if live:
                handler.release_if_idle()
            if sdk.poll() is not None or adapter.poll() is not None or not bridge.thread.is_alive():
                raise RuntimeError('NX navigation process exited')
    finally:
        server.stop(0).wait(1)
        bridge.close()
        chassis._stop_processes()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
