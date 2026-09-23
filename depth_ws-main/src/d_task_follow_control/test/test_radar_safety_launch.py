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
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger


@pytest.mark.launch_test
def generate_test_description():
    radar_manager = launch_ros.actions.Node(
        package='d_task_follow_control',
        executable='radar_localization_manager',
        name='radar_localization_manager',
        parameters=[{
            'command': ['/bin/sleep', '30'],
            'detect_external_stack': False,
            'autostart': True,
            'autostart_discovery_delay_s': 0.1,
            'monitor_rate_hz': 20.0,
            'radar_odom_rate_window_s': 0.5,
            'radar_stable_time_s': 0.5,
            'radar_odom_min_rate_hz': 8.0,
            'radar_odom_timeout_s': 0.20,
            'radar_odom_max_gap_s': 0.15,
            'radar_odom_max_age_s': 0.15,
        }],
        output='screen',
    )
    controller = launch_ros.actions.Node(
        package='d_task_follow_control',
        executable='d_task_follow_control_node',
        name='d_task_follow_control',
        parameters=[{
            'require_vision_node': False,
            'require_radar_health': True,
            'radar_health_timeout_s': 0.20,
            'require_estimator_status': True,
            'require_local_reset_monitor': True,
            'local_pose_rate_window_s': 0.30,
            'local_pose_min_rate_hz': 8.0,
            'estimator_stable_time_s': 0.30,
            'estimator_status_timeout_s': 0.30,
            'reset_stable_time_s': 0.30,
            'state_timeout_s': 0.30,
            'pose_timeout_s': 0.30,
            'offboard_prestream_s': 1.0,
            'mission_timeout_s': 20.0,
        }],
        output='screen',
    )
    return launch.LaunchDescription([
        radar_manager,
        controller,
        launch_testing.actions.ReadyToTest(),
    ])


class TestRadarSafety(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('radar_safety_test')
        cls.mode = 'POSCTL'
        cls.armed = False
        cls.publish_radar = True
        cls.pose_z = 0.0
        cls.states = []
        cls.statuses = []
        cls.mode_requests = []
        cls.message_interval_requests = []

        cls.state_pub = cls.node.create_publisher(State, '/mavros/state', 10)
        cls.pose_pub = cls.node.create_publisher(
            PoseStamped, '/mavros/local_position/pose', 10)
        cls.radar_pub = cls.node.create_publisher(Odometry, '/Odometry', 10)
        cls.estimator_pub = cls.node.create_publisher(
            EstimatorStatus, '/mavros/estimator_status', 10)
        cls.node.create_subscription(
            String, '/mission/state', cls._on_state, 10)
        cls.node.create_subscription(
            String, '/mission/status', cls._on_status, 10)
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
    def _on_state(cls, message):
        cls.states.append(message.data)

    @classmethod
    def _on_status(cls, message):
        cls.statuses.append(message.data)

    @classmethod
    def _set_mode(cls, request, response):
        cls.mode_requests.append(request.custom_mode)
        cls.mode = request.custom_mode
        if cls.mode == 'AUTO.LAND':
            cls.armed = False
        response.mode_sent = True
        return response

    @classmethod
    def _set_armed(cls, request, response):
        cls.armed = request.value
        response.success = True
        response.result = 0
        return response

    @classmethod
    def _set_message_interval(cls, request, response):
        cls.message_interval_requests.append(
            (request.message_id, request.message_rate))
        response.success = True
        return response

    @classmethod
    def _publish_inputs(cls):
        stamp = cls.node.get_clock().now().to_msg()

        state = State()
        state.connected = True
        state.armed = cls.armed
        state.mode = cls.mode
        cls.state_pub.publish(state)

        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = 'map'
        pose.pose.position.z = cls.pose_z
        pose.pose.orientation.w = 1.0
        cls.pose_pub.publish(pose)

        if cls.publish_radar:
            odometry = Odometry()
            odometry.header.stamp = stamp
            odometry.header.frame_id = 'camera_init'
            odometry.child_frame_id = 'body'
            odometry.pose.pose.orientation.w = 1.0
            cls.radar_pub.publish(odometry)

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
        self.fail('timed out waiting for radar safety state')

    def test_radar_timeout_aborts_mission_and_preserves_fault_reason(self):
        self._spin_until(lambda: bool(self.message_interval_requests))
        message_id, message_rate = self.message_interval_requests[-1]
        self.assertEqual(message_id, 230)
        self.assertAlmostEqual(message_rate, 10.0)
        self._spin_until(
            lambda: self.node.count_subscribers('/Odometry') == 1)
        self._spin_until(
            lambda: any('radar_receive_rate_hz=' in item for item in self.statuses))
        self._spin_until(lambda: any(
            'radar_manager=ready' in item for item in self.statuses))

        client = self.node.create_client(Trigger, '/mission/start')
        self.assertTrue(client.wait_for_service(timeout_sec=5.0))
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        self.assertTrue(future.result().success, future.result().message)
        self._spin_until(lambda: self.armed, timeout_sec=3.0)

        type(self).publish_radar = False
        self._spin_until(lambda: 'LANDING' in self.states)
        self._spin_until(lambda: 'AUTO.LAND' in self.mode_requests)
        self._spin_until(lambda: any(
            'fault_reason="雷达定位故障' in item
            for item in self.statuses
        ))
        self.node.destroy_client(client)
