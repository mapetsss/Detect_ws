import time
import unittest
from pathlib import Path

import launch
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


@pytest.mark.launch_test
def generate_test_description():
    package_root = Path(__file__).resolve().parents[1]
    application = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(package_root / 'launch' / 'd_task_follow.launch.py')),
        launch_arguments={
            'control_config': str(
                package_root / 'test' / 'startup_sequence.yaml'),
            # Match the integer-looking value supplied by the systemd shell.
            'radar_ready_timeout_s': '120',
            'start_vision': 'false',
            'start_servo': 'false',
            'start_nanodap_trigger': 'false',
        }.items(),
    )
    return launch.LaunchDescription([
        application,
        launch_testing.actions.ReadyToTest(),
    ])


class TestStartupSequence(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('startup_sequence_test')
        cls.publish_odometry = False
        cls.mission_states = []
        cls.radar_ready = False
        cls.odom_pub = cls.node.create_publisher(Odometry, '/Odometry', 10)
        cls.state_pub = cls.node.create_publisher(State, '/mavros/state', 10)
        cls.pose_pub = cls.node.create_publisher(
            PoseStamped, '/mavros/local_position/pose', 10)
        state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        cls.node.create_subscription(
            String, '/mission/state', cls._on_state, state_qos)
        cls.node.create_subscription(
            Bool, '/radar_localization/ready', cls._on_radar_ready, state_qos)
        cls.node.create_service(SetMode, '/mavros/set_mode', cls._set_mode)
        cls.node.create_service(
            CommandBool, '/mavros/cmd/arming', cls._set_armed)
        cls.node.create_timer(0.05, cls._publish_odometry)
        cls.node.create_timer(0.05, cls._publish_mavros_inputs)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_state(cls, message):
        cls.mission_states.append(message.data)

    @classmethod
    def _on_radar_ready(cls, message):
        cls.radar_ready = message.data

    @classmethod
    def _set_mode(cls, _request, response):
        response.mode_sent = True
        return response

    @classmethod
    def _set_armed(cls, _request, response):
        response.success = True
        return response

    @classmethod
    def _publish_mavros_inputs(cls):
        state = State()
        state.connected = True
        state.armed = False
        state.mode = 'POSCTL'
        cls.state_pub.publish(state)

        pose = PoseStamped()
        pose.header.stamp = cls.node.get_clock().now().to_msg()
        pose.header.frame_id = 'map'
        pose.pose.orientation.w = 1.0
        cls.pose_pub.publish(pose)

    @classmethod
    def _publish_odometry(cls):
        if not cls.publish_odometry:
            return
        message = Odometry()
        message.header.stamp = cls.node.get_clock().now().to_msg()
        message.header.frame_id = 'camera_init'
        message.child_frame_id = 'body'
        message.pose.pose.orientation.w = 1.0
        cls.odom_pub.publish(message)

    def _spin_until(self, predicate, timeout_sec=6.0):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if predicate():
                return
        self.fail('timed out waiting for startup sequence state')

    def test_mission_nodes_start_only_after_healthy_radar(self):
        self._spin_until(lambda: self.node.count_subscribers('/Odometry') == 1)
        no_mission_deadline = time.monotonic() + 0.75
        while time.monotonic() < no_mission_deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)
        client = self.node.create_client(Trigger, '/mission/start')
        self.assertEqual(
            self.node.count_publishers('/mavros/setpoint_raw/local'), 0)
        self.assertFalse(client.service_is_ready())
        self.assertEqual(self.mission_states, [])

        type(self).publish_odometry = True
        self._spin_until(lambda: self.radar_ready)
        self._spin_until(
            lambda: self.node.count_publishers(
                '/mavros/setpoint_raw/local') == 1)
        self._spin_until(lambda: client.service_is_ready())
        self._spin_until(lambda: 'WAITING' in self.mission_states)
        self.assertIn('WAITING', self.mission_states)
        self.node.destroy_client(client)
