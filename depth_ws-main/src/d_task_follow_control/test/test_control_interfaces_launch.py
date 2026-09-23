import time
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import pytest
import rclpy
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger


@pytest.mark.launch_test
def generate_test_description():
    servo = launch_ros.actions.Node(
        package='d_task_follow_control',
        executable='servo_driver_node',
        name='servo_driver_node',
        parameters=[{
            'dry_run': True,
            'home_angle': 0.0,
            'drop_angle': 90.0,
        }],
        output='screen',
    )
    controller = launch_ros.actions.Node(
        package='d_task_follow_control',
        executable='d_task_follow_control_node',
        name='d_task_follow_control',
        parameters=[{
            'require_vision_node': False,
            'require_radar_health': False,
        }],
        output='screen',
    )
    return launch.LaunchDescription([
        servo,
        controller,
        launch_testing.actions.ReadyToTest(),
    ])


class TestControlInterfaces(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('control_interfaces_test')
        cls.radar_start_requests = 0
        cls.radar_start_service = cls.node.create_service(
            Trigger,
            '/radar_localization/start',
            cls._start_radar,
        )

    @classmethod
    def _start_radar(cls, _request, response):
        cls.radar_start_requests += 1
        response.success = True
        response.message = 'test localization started'
        return response

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _wait_for_graph(self):
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            if self.node.count_publishers('/mavros/setpoint_raw/local') == 1:
                return
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.fail('controller publisher did not appear')

    def test_controller_owns_only_raw_local_setpoint(self):
        self._wait_for_graph()
        self.assertEqual(
            self.node.count_publishers('/mavros/setpoint_raw/local'), 1)
        self.assertEqual(
            self.node.count_publishers('/mavros/setpoint_position/local'), 0)
        self.assertEqual(
            self.node.count_publishers('/mavros/setpoint_velocity/cmd_vel'), 0)

    def test_controller_does_not_start_or_subscribe_to_radar(self):
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.assertEqual(self.radar_start_requests, 0)
        self.assertEqual(self.node.count_subscribers('/Odometry'), 0)

    def test_start_is_rejected_without_mavros_preflight_data(self):
        client = self.node.create_client(Trigger, '/mission/start')
        self.assertTrue(client.wait_for_service(timeout_sec=5.0))
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        self.assertIsNotNone(future.result())
        self.assertFalse(future.result().success)
        self.node.destroy_client(client)

    def test_payload_servo_service_succeeds_in_dry_run(self):
        client = self.node.create_client(Trigger, '/servo/big_90')
        self.assertTrue(client.wait_for_service(timeout_sec=5.0))
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        self.assertIsNotNone(future.result())
        self.assertTrue(future.result().success, future.result().message)
        self.assertIn('90.0', future.result().message)
        self.node.destroy_client(client)

    def test_return_policy_is_dynamically_validated(self):
        client = self.node.create_client(
            SetParameters,
            '/d_task_follow_control/set_parameters',
        )
        self.assertTrue(client.wait_for_service(timeout_sec=5.0))

        valid_request = SetParameters.Request()
        valid_request.parameters = [
            Parameter('return_policy', value='manual_only').to_parameter_msg(),
            Parameter('return_delay_s', value=2.5).to_parameter_msg(),
        ]
        valid_future = client.call_async(valid_request)
        rclpy.spin_until_future_complete(
            self.node, valid_future, timeout_sec=5.0)
        self.assertTrue(all(
            result.successful
            for result in valid_future.result().results
        ))

        invalid_request = SetParameters.Request()
        invalid_request.parameters = [
            Parameter(
                'return_policy', value='after_return'
            ).to_parameter_msg(),
        ]
        invalid_future = client.call_async(invalid_request)
        rclpy.spin_until_future_complete(
            self.node, invalid_future, timeout_sec=5.0)
        self.assertFalse(invalid_future.result().results[0].successful)
        self.node.destroy_client(client)
