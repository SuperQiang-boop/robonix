"""Open the NX session only after Scene starts, then monitor real odometry."""
from collections import deque
import os
from pathlib import Path
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32
from robonix_api import ATLAS


def main():
    states = {p.id: p.state.name for p in ATLAS.query(raise_on_error=True)}
    required = ('mapping', 'cad_teb', 'scene', 'g1_chassis', 'g1_arm', 'semantic_navigation')
    if any(states.get(p) != 'ACTIVE' for p in required):
        raise RuntimeError(f'NX startup incomplete: {states}')
    rclpy.init()
    node = rclpy.create_node('nx_feedback_check')
    good = deque(maxlen=5)
    stamps = deque(maxlen=10)

    def confidence(msg):
        if .9 <= msg.data <= 1:
            good.append(time.monotonic())
        else:
            good.clear()

    node.create_subscription(Float32, '/localization_3d_confidence', confidence, qos_profile_sensor_data)
    topic = '/g1_standby/odom'
    node.create_subscription(Odometry, topic, lambda _: stamps.append(time.monotonic()), qos_profile_sensor_data)
    deadline = time.monotonic() + 15
    while len(good) < 5 or time.monotonic() - good[0] > 2:
        if time.monotonic() > deadline:
            raise RuntimeError('localization not stable')
        rclpy.spin_once(node, timeout_sec=.2)
    if node.count_publishers(topic) != 1 or stamps:
        raise RuntimeError('unexpected odometry source')
    Path(os.environ['G1_IPC_SOCKET'] + '.ready').touch(exist_ok=False)
    deadline = time.monotonic() + 10
    ready = False
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=.1)
        now = time.monotonic()
        if not ready and len(stamps) == 10 and now - stamps[0] < .6:
            print('NX', os.environ['G1_NX_MODE'], 'ready, odometry received', flush=True)
            ready = True
        if (ready and now - stamps[-1] > 1) or (not ready and now > deadline):
            raise RuntimeError('NX odometry lost, restart required')


if __name__ == '__main__':
    main()
