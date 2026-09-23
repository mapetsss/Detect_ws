import os
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger

from d_task_follow_control.nanodap_mission_trigger import NanoDapMissionTrigger


def spin_until(executor, predicate, timeout=2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.02)
        if predicate():
            return True
    return False


def test_serial_trigger_calls_mission_start_once_during_cooldown():
    master_fd, slave_fd = os.openpty()
    slave_path = os.ttyname(slave_fd)
    rclpy.init(args=[
        '--ros-args',
        '-p', f'port:={slave_path}',
        '-p', 'poll_rate_hz:=100.0',
        '-p', 'trigger_cooldown_s:=1.0',
        '-p', 'mission_start_service:=/test/nanodap_mission_start',
    ])

    service_node = Node('fake_mission_start_server')
    calls = []

    def start_mission(_request, response):
        calls.append(time.monotonic())
        response.success = True
        response.message = 'test mission started'
        return response

    service_node.create_service(
        Trigger, '/test/nanodap_mission_start', start_mission)
    trigger_node = NanoDapMissionTrigger()
    executor = SingleThreadedExecutor()
    executor.add_node(service_node)
    executor.add_node(trigger_node)

    try:
        assert spin_until(executor, lambda: trigger_node._device is not None)
        os.write(master_fd, bytes.fromhex('AA 01 01 01'))
        assert spin_until(executor, lambda: len(calls) == 1)

        os.write(master_fd, bytes.fromhex('AA 01 01 01'))
        end = time.monotonic() + 0.25
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.02)
        assert len(calls) == 1
    finally:
        executor.remove_node(trigger_node)
        executor.remove_node(service_node)
        trigger_node.destroy_node()
        service_node.destroy_node()
        executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()
        os.close(master_fd)
        os.close(slave_fd)
