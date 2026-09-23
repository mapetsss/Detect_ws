import math
import time
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import EstimatorStatus, State
from mavros_msgs.srv import CommandBool, MessageInterval, SetMode
from std_msgs.msg import String
from std_srvs.srv import Trigger


@pytest.mark.launch_test
def generate_test_description():
    controller = launch_ros.actions.Node(
        package='d_task_follow_control',
        executable='d_task_follow_control_node',
        name='d_task_follow_control',
        parameters=[{
            'status_rate_hz': 10.0,
            'require_vision_node': False,
            'require_radar_health': False,
            'require_estimator_status': True,
            'require_local_reset_monitor': True,
            'local_pose_rate_window_s': 0.30,
            'local_pose_min_rate_hz': 8.0,
            'estimator_stable_time_s': 0.80,
            'estimator_status_timeout_s': 0.30,
            'reset_stable_time_s': 1.0,
            'reset_heading_threshold_deg': 20.0,
            'state_timeout_s': 0.30,
            'pose_timeout_s': 0.30,
        }],
        output='screen',
    )
    return launch.LaunchDescription([
        controller,
        launch_testing.actions.ReadyToTest(),
    ])


class TestResetMonitorStartup(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('reset_monitor_startup_test')
        cls.started_at = time.monotonic()
        cls.forced_yaw_deg = None
        cls.statuses = []
        cls.states = []
        cls.arm_requests = []

        cls.state_pub = cls.node.create_publisher(State, '/mavros/state', 10)
        cls.pose_pub = cls.node.create_publisher(
            PoseStamped, '/mavros/local_position/pose', 10)
        cls.estimator_pub = cls.node.create_publisher(
            EstimatorStatus, '/mavros/estimator_status', 10)
        cls.node.create_subscription(
            String, '/mission/status', cls._on_status, 10)
        cls.node.create_subscription(
            String, '/mission/state', cls._on_state, 10)
        cls.node.create_service(SetMode, '/mavros/set_mode', cls._set_mode)
        cls.node.create_service(
            CommandBool, '/mavros/cmd/arming', cls._set_armed)
        cls.node.create_service(
            MessageInterval,
            '/mavros/set_message_interval',
            cls._set_message_interval,
        )
        cls.node.create_timer(0.05, cls._publish_inputs)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_status(cls, message):
        cls.statuses.append(message.data)

    @classmethod
    def _on_state(cls, message):
        cls.states.append(message.data)

    @classmethod
    def _set_mode(cls, _request, response):
        response.mode_sent = True
        return response

    @classmethod
    def _set_armed(cls, request, response):
        cls.arm_requests.append(request.value)
        response.success = True
        response.result = 0
        return response

    @classmethod
    def _set_message_interval(cls, _request, response):
        response.success = True
        return response

    @classmethod
    def _startup_yaw_deg(cls):
        if cls.forced_yaw_deg is not None:
            return cls.forced_yaw_deg
        elapsed = time.monotonic() - cls.started_at
        if elapsed < 0.12:
            return 0.0
        if elapsed < 0.24:
            return 90.0
        return 94.0

    @classmethod
    def _publish_inputs(cls):
        stamp = cls.node.get_clock().now().to_msg()

        state = State()
        state.connected = True
        state.armed = False
        state.mode = 'POSCTL'
        cls.state_pub.publish(state)

        yaw_rad = math.radians(cls._startup_yaw_deg())
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = 'map'
        pose.pose.orientation.z = math.sin(yaw_rad / 2.0)
        pose.pose.orientation.w = math.cos(yaw_rad / 2.0)
        cls.pose_pub.publish(pose)

        estimator = EstimatorStatus()
        estimator.header.stamp = stamp
        estimator.attitude_status_flag = True
        estimator.velocity_horiz_status_flag = True
        estimator.velocity_vert_status_flag = True
        estimator.pos_horiz_rel_status_flag = True
        estimator.pos_vert_abs_status_flag = True
        cls.estimator_pub.publish(estimator)

    def _spin_until(self, predicate, timeout_sec=5.0):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if predicate():
                return
        self.fail('timed out waiting for reset-monitor state')

    def _call_start(self):
        client = self.node.create_client(Trigger, '/mission/start')
        self.assertTrue(client.wait_for_service(timeout_sec=3.0))
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=3.0)
        self.assertIsNotNone(future.result())
        self.node.destroy_client(client)
        return future.result()

    def test_startup_yaw_changes_are_ignored_until_baseline_is_ready(self):
        self._spin_until(lambda: any(
            'reset_monitor=initializing' in item for item in self.statuses))
        self.assertFalse(self.arm_requests)
        self.assertIn('state=WAITING', self.statuses[-1])

        self._spin_until(lambda: any(
            'reset_monitor=ready' in item for item in self.statuses))
        ready_status = next(
            item for item in reversed(self.statuses)
            if 'reset_monitor=ready' in item
        )
        self.assertIn('reason="等待显式起飞命令"', ready_status)
        self.assertIn('xy_reset_counter=0', ready_status)
        self.assertIn('z_reset_counter=0', ready_status)
        self.assertIn('heading_reset_counter=0', ready_status)
        self.assertFalse(self.arm_requests)

        type(self).forced_yaw_deg = 130.0
        self._spin_until(lambda: any(
            'heading_reset_counter=1' in item for item in self.statuses))

        response = self._call_start()
        self.assertFalse(response.success)
        self.assertIn('最近', response.message)
        self.assertIn('state=WAITING', self.statuses[-1])
        self.assertFalse(self.arm_requests)
