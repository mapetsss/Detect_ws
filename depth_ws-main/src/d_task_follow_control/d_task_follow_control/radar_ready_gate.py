from __future__ import annotations

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool


class RadarReadyGate(Node):

    def __init__(self) -> None:
        super().__init__('radar_ready_gate')
        self.declare_parameter('ready_topic', '/radar_localization/ready')
        self.declare_parameter('timeout_s', 120.0)

        ready_topic = str(self.get_parameter('ready_topic').value)
        self._timeout_s = float(self.get_parameter('timeout_s').value)
        if not ready_topic:
            raise ValueError('ready_topic must not be empty')
        if self._timeout_s <= 0.0:
            raise ValueError('timeout_s must be positive')

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._started_at = time.monotonic()
        self.exit_code = None
        self._subscription = self.create_subscription(
            Bool, ready_topic, self._on_ready, qos)
        self._timeout_timer = self.create_timer(0.1, self._check_timeout)
        self.get_logger().info(
            f'Waiting up to {self._timeout_s:.1f} s for '
            f'{ready_topic}=true')

    def _on_ready(self, message: Bool) -> None:
        if self.exit_code is not None or not message.data:
            return
        self.exit_code = 0
        self.get_logger().info(
            'Radar localization is ready; releasing mission nodes')

    def _check_timeout(self) -> None:
        if self.exit_code is not None:
            return
        elapsed = time.monotonic() - self._started_at
        if elapsed < self._timeout_s:
            return
        self.exit_code = 1
        self.get_logger().error(
            f'Radar localization did not become ready within '
            f'{self._timeout_s:.1f} s')


def main() -> int:
    rclpy.init()
    node = None
    try:
        node = RadarReadyGate()
        while rclpy.ok() and node.exit_code is None:
            rclpy.spin_once(node, timeout_sec=0.2)
        return node.exit_code if node.exit_code is not None else 0
    except KeyboardInterrupt:
        return 0
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
