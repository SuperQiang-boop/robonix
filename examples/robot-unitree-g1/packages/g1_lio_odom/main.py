"""Manage Point-LIO with the G1 deployment's existing Mid360 driver."""

from concurrent.futures import Future
import logging
import os
import signal
from threading import Event, Thread

import rclpy
from rclpy.exceptions import InvalidTopicNameException
from rclpy.signals import SignalHandlerOptions
from rclpy.validate_full_topic_name import validate_full_topic_name
from robonix_api import ATLAS, Err, Ok, Primitive

from point_lio import EXECUTABLE, ODOM_TOPIC, PointLio


cap = Primitive(id="g1_lio_odom", namespace="robonix/primitive/chassis")
IMU = "robonix/primitive/imu/imu"
stop = Event()
worker = None
imu_provider = None
lidar_topic = None


@cap.on_init
def initialize(cfg):
    global lidar_topic, imu_provider
    if not os.environ.get("G1_POINT_LIO_SSH") and not os.access(EXECUTABLE, os.X_OK):
        return Err(f"Point-LIO executable missing at {EXECUTABLE}. Run bash scripts/build.sh")
    if worker is not None:
        return Err("deactivate Point-LIO before reconfiguring it")
    providers = cfg.get("sensor_providers")
    imu_provider = providers.get("imu") if isinstance(providers, dict) else None
    lidar_topic = cfg.get("lidar_topic", "")
    if not isinstance(imu_provider, str) or not imu_provider.strip():
        return Err("sensor_providers.imu must identify the Mid360 IMU")
    try:
        validate_full_topic_name(lidar_topic)
    except (TypeError, ValueError, InvalidTopicNameException) as exc:
        return Err(f"invalid raw lidar_topic: {exc}")
    return Ok()


def run(imu_topic, ready):
    try:
        node = PointLio(navigation=True, lidar_topic=lidar_topic, imu_topic=imu_topic)
        try:
            node.run(stop, ready)
        finally:
            node.destroy_node()
        if not stop.is_set():
            raise RuntimeError("Point-LIO stopped unexpectedly")
    except Exception as exc:
        if not ready.done():
            ready.set_exception(exc)
        elif not stop.is_set():
            # End this primitive's registration if the stream dies after activation.
            logging.exception("Point-LIO failed while active: %r", exc)
            os.kill(os.getpid(), signal.SIGTERM)


@cap.on_activate
def activate():
    global worker
    if worker is not None:
        return Err("Point-LIO is already running")
    if not imu_provider:
        return Err("initialize Point-LIO before activation")
    try:
        records = ATLAS.find_capability(contract_id=IMU, transport="ros2", provider_id=imu_provider)
        if len(records) != 1:
            return Err(f"expected one IMU from {imu_provider}")
        with cap.connect_capability(records[0], IMU, "ros2") as channel:
            imu_topic = channel.endpoint
            validate_full_topic_name(imu_topic)
        stop.clear()
        ready = Future()
        thread = Thread(target=run, args=(imu_topic, ready))
        thread.start()
        worker = thread
        ready.result(timeout=22)
        cap.declare_ros2_topic("robonix/primitive/chassis/odom", ODOM_TOPIC, qos="reliable")
    except Exception as exc:
        deactivate()
        return Err(f"Point-LIO activation failed: {exc!r}")
    return Ok()


@cap.on_deactivate
@cap.on_shutdown
def deactivate():
    global worker
    stop.set()
    if worker is not None:
        worker.join(timeout=6)
        if worker.is_alive():
            return Err("Point-LIO did not stop within 6 s")
        worker = None
    return Ok()


if __name__ == "__main__":
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    try:
        cap.run()
    finally:
        rclpy.try_shutdown()
