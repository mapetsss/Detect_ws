#!/usr/bin/env python3

from __future__ import annotations

import time
from typing import Callable, Optional

import rclpy
import serial
from rclpy.node import Node
from serial import SerialException
from std_srvs.srv import Trigger


FRAME_PREFIX = bytes((0xAA, 0x01, 0x01))


class FrameParser:
    """Find AA 01 01 XX frames in an arbitrary serial byte stream."""

    def __init__(self, on_value: Callable[[int], None]) -> None:
        self._buffer = bytearray()
        self._on_value = on_value

    def feed(self, data: bytes) -> None:
        self._buffer.extend(data)
        while True:
            start = self._buffer.find(FRAME_PREFIX)
            if start < 0:
                keep = min(len(self._buffer), len(FRAME_PREFIX) - 1)
                if keep:
                    del self._buffer[:-keep]
                else:
                    self._buffer.clear()
                return
            if start:
                del self._buffer[:start]
            if len(self._buffer) < 4:
                return

            value = self._buffer[3]
            del self._buffer[:4]
            self._on_value(value)


class NanoDapMissionTrigger(Node):

    def __init__(self) -> None:
        super().__init__('nanodap_mission_trigger')
        self.declare_parameter(
            'port',
            '/dev/serial/by-id/'
            'usb-muselab-tech.com_CMSIS-DAP-MuseLab_0001A0000002-if00',
        )
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('poll_rate_hz', 50.0)
        self.declare_parameter('reconnect_period_s', 2.0)
        self.declare_parameter('trigger_value', 1)
        self.declare_parameter('trigger_cooldown_s', 2.0)
        self.declare_parameter('mission_start_service', '/mission/start')

        self._port = str(self.get_parameter('port').value)
        self._baudrate = int(self.get_parameter('baudrate').value)
        poll_rate = float(self.get_parameter('poll_rate_hz').value)
        self._reconnect_period = max(
            0.1, float(self.get_parameter('reconnect_period_s').value))
        self._trigger_value = int(self.get_parameter('trigger_value').value)
        self._cooldown = max(
            0.0, float(self.get_parameter('trigger_cooldown_s').value))
        self._service_name = str(
            self.get_parameter('mission_start_service').value)

        if not self._port:
            raise ValueError('port must not be empty')
        if self._baudrate <= 0:
            raise ValueError('baudrate must be positive')
        if poll_rate <= 0.0:
            raise ValueError('poll_rate_hz must be positive')
        if not 0 <= self._trigger_value <= 255:
            raise ValueError('trigger_value must be in [0, 255]')
        if not self._service_name:
            raise ValueError('mission_start_service must not be empty')

        self._device: Optional[serial.Serial] = None
        self._last_open_attempt = -float('inf')
        self._last_trigger_at = -float('inf')
        self._request_pending = False
        self._trigger_queued = False
        self._parser = FrameParser(self._on_frame)
        self._client = self.create_client(Trigger, self._service_name)
        self._timer = self.create_timer(1.0 / poll_rate, self._poll)

        self.get_logger().info(
            f'NanoDAP trigger ready: {self._port} at {self._baudrate} baud; '
            f'AA 01 01 {self._trigger_value:02X} -> {self._service_name}'
        )

    def _open_serial(self) -> None:
        now = time.monotonic()
        if now - self._last_open_attempt < self._reconnect_period:
            return
        self._last_open_attempt = now
        try:
            self._device = serial.Serial(
                port=self._port,
                baudrate=self._baudrate,
                timeout=0,
            )
            self.get_logger().info(f'NanoDAP serial port opened: {self._port}')
        except (SerialException, OSError) as error:
            self._device = None
            self.get_logger().warn(f'cannot open NanoDAP serial port: {error}')

    def _close_serial(self) -> None:
        if self._device is None:
            return
        try:
            self._device.close()
        except (SerialException, OSError):
            pass
        self._device = None

    def _poll(self) -> None:
        if self._device is None:
            self._open_serial()
        if self._device is not None:
            try:
                chunk = self._device.read(self._device.in_waiting or 1)
                if chunk:
                    self._parser.feed(chunk)
            except (SerialException, OSError) as error:
                self.get_logger().error(f'NanoDAP serial read failed: {error}')
                self._close_serial()

        self._send_queued_trigger()

    def _on_frame(self, value: int) -> None:
        self.get_logger().info(f'NanoDAP received target byte 0x{value:02X} ({value})')
        if value != self._trigger_value:
            return

        now = time.monotonic()
        if self._request_pending or self._trigger_queued:
            self.get_logger().warn('mission start request already pending; frame ignored')
            return
        if now - self._last_trigger_at < self._cooldown:
            self.get_logger().warn('NanoDAP trigger is in cooldown; frame ignored')
            return

        self._last_trigger_at = now
        self._trigger_queued = True
        self.get_logger().info(
            f'NanoDAP trigger 0x{value:02X} accepted; calling {self._service_name}'
        )
        self._send_queued_trigger()

    def _send_queued_trigger(self) -> None:
        if not self._trigger_queued or self._request_pending:
            return
        if not self._client.service_is_ready():
            return

        self._trigger_queued = False
        self._request_pending = True
        future = self._client.call_async(Trigger.Request())
        future.add_done_callback(self._on_service_response)

    def _on_service_response(self, future) -> None:
        self._request_pending = False
        try:
            response = future.result()
        except Exception as error:  # noqa: BLE001
            self.get_logger().error(
                f'{self._service_name} call failed: {error}')
            return

        if response.success:
            self.get_logger().info(
                f'{self._service_name} succeeded: {response.message}')
        else:
            self.get_logger().error(
                f'{self._service_name} rejected the request: {response.message}')

    def destroy_node(self):
        self._close_serial()
        return super().destroy_node()


def main() -> None:
    rclpy.init()
    node = None
    try:
        node = NanoDapMissionTrigger()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
