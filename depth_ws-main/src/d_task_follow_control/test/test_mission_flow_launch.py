import time
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import pytest
import rclpy
from car_vision_msgs.msg import CarTarget
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import CommandBool, SetMode
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


@pytest.mark.launch_test
def generate_test_description():
    controller = launch_ros.actions.Node(
        package='d_task_follow_control',
        executable='d_task_follow_control_node',
        name='d_task_follow_control',
        parameters=[{
            'flight_height_m': 1.20,
            'hover_stable_time_s': 0.10,
            'takeoff_climb_rate_mps': 1.0,
            'offboard_prestream_s': 1.0,
            'center_stable_time_s': 0.10,
            'waypoint_stable_time_s': 0.10,
            'local_pose_min_rate_hz': 8.0,
            'local_pose_rate_window_s': 1.0,
            'state_timeout_s': 0.20,
            'mavros_disconnect_grace_s': 0.40,
            'vision_start_timeout_s': 1.0,
            'vision_runtime_loss_timeout_s': 0.30,
            'drop_enabled': True,
            'drop_max_attempts': 2,
            'drop_timeout_s': 0.30,
            'return_policy': 'after_drop',
            'return_delay_s': 0.0,
            'mission_timeout_s': 20.0,
            'require_radar_health': False,
            'require_estimator_status': False,
            'require_local_reset_monitor': False,
        }],
        output='screen',
    )
    return launch.LaunchDescription([
        controller,
        launch_testing.actions.ReadyToTest(),
    ])


class TestMissionFlow(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('mission_flow_test')
        cls.mode = 'POSCTL'
        cls.armed = False
        cls.mavros_connected = True
        cls.publish_mavros_state = True
        cls.publish_local_pose = True
        cls.local_pose_publish_every_n_ticks = 10
        cls.flight_state_tick_count = 0
        cls.pose_x = 0.0
        cls.pose_y = 0.0
        cls.pose_z = 0.0
        cls.vision_enabled = False
        cls.vision_ready = False
        cls.target_grid = 7
        cls.mission_states = []
        cls.mission_state_events = []
        cls.raw_commands = []
        cls.mode_requests = []
        cls.drop_behavior = 'fail'
        cls.drop_service_calls = 0

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        cls.state_pub = cls.node.create_publisher(State, '/mavros/state', 10)
        cls.pose_pub = cls.node.create_publisher(
            PoseStamped, '/mavros/local_position/pose', 10)
        cls.vision_ready_pub = cls.node.create_publisher(
            Bool, '/car_vision/ready', latched_qos)
        cls.target_pub = cls.node.create_publisher(
            CarTarget, '/car_vision/target', 10)

        cls.node.create_subscription(
            Bool, '/car_vision/enable', cls._on_vision_enable, latched_qos)
        cls.node.create_subscription(
            PositionTarget,
            '/mavros/setpoint_raw/local',
            cls._on_raw_command,
            10,
        )
        cls.node.create_subscription(
            String, '/mission/state', cls._on_mission_state, latched_qos)

        cls.node.create_service(SetMode, '/mavros/set_mode', cls._set_mode)
        cls.node.create_service(
            CommandBool, '/mavros/cmd/arming', cls._set_armed)
        cls.node.create_service(
            Trigger, '/servo/big_90', cls._drop_payload)
        cls.node.create_timer(0.02, cls._publish_flight_state)
        cls.node.create_timer(0.05, cls._publish_target)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _set_mode(cls, request, response):
        cls.mode_requests.append(request.custom_mode)
        cls.mode = request.custom_mode
        response.mode_sent = True
        if cls.mode == 'AUTO.LAND':
            cls.armed = False
        return response

    @classmethod
    def _set_armed(cls, request, response):
        cls.armed = request.value
        response.success = True
        response.result = 0
        return response

    @classmethod
    def _drop_payload(cls, _request, response):
        cls.drop_service_calls += 1
        response.success = cls.drop_behavior == 'success'
        response.message = (
            'test payload released' if response.success
            else 'simulated servo failure')
        return response

    @classmethod
    def _publish_flight_state(cls):
        cls.flight_state_tick_count += 1
        state = State()
        state.connected = cls.mavros_connected
        state.armed = cls.armed
        state.mode = cls.mode
        if cls.publish_mavros_state:
            cls.state_pub.publish(state)

        if (cls.publish_local_pose and
                cls.flight_state_tick_count %
                cls.local_pose_publish_every_n_ticks == 0):
            pose = PoseStamped()
            pose.header.stamp = cls.node.get_clock().now().to_msg()
            pose.header.frame_id = 'map'
            pose.pose.position.x = cls.pose_x
            pose.pose.position.y = cls.pose_y
            pose.pose.position.z = cls.pose_z
            pose.pose.orientation.w = 1.0
            cls.pose_pub.publish(pose)

        cls._publish_vision_ready()

    @classmethod
    def _publish_vision_ready(cls):
        ready = Bool()
        ready.data = cls.vision_ready
        cls.vision_ready_pub.publish(ready)

    @classmethod
    def _publish_target(cls):
        if not cls.vision_enabled or not cls.vision_ready:
            return
        target = CarTarget()
        target.header.stamp = cls.node.get_clock().now().to_msg()
        target.valid = True
        target.grid_id = cls.target_grid
        target.error_u_px = 0.0
        target.error_v_px = -100.0 if cls.target_grid == 7 else 0.0
        target.target_depth_m = 1.0
        target.target_height_m = 0.2
        target.confidence = 0.9
        cls.target_pub.publish(target)

    @classmethod
    def _on_vision_enable(cls, message):
        cls.vision_enabled = message.data
        if not message.data:
            cls.vision_ready = False
            cls._publish_vision_ready()

    @classmethod
    def _on_mission_state(cls, message):
        cls.mission_states.append(message.data)
        cls.mission_state_events.append((message.data, time.monotonic()))

    @classmethod
    def _on_raw_command(cls, message):
        cls.raw_commands.append(message)
        if not message.type_mask & PositionTarget.IGNORE_PX:
            cls.pose_x = message.position.x
        if not message.type_mask & PositionTarget.IGNORE_PY:
            cls.pose_y = message.position.y
        if not message.type_mask & PositionTarget.IGNORE_PZ:
            cls.pose_z = message.position.z

    @classmethod
    def _set_vision_ready(cls, ready):
        cls.vision_ready = ready
        cls._publish_vision_ready()

    def _spin_until(self, predicate, timeout_sec=10.0):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if predicate():
                return
        self.fail('timed out waiting for simulated mission state')

    def _spin_for(self, duration_sec):
        deadline = time.monotonic() + duration_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def _call_trigger(self, service_name, timeout_sec=5.0):
        client = self.node.create_client(Trigger, service_name)
        self.assertTrue(client.wait_for_service(timeout_sec=timeout_sec))
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(
            self.node, future, timeout_sec=timeout_sec)
        self.assertIsNotNone(future.result())
        self.node.destroy_client(client)
        return future.result()

    def test_delayed_vision_position_follow_and_runtime_return(self):
        self._spin_until(
            lambda: self.node.count_subscribers('/mavros/state') > 0,
            timeout_sec=5.0,
        )
        self._spin_until(
            lambda: self.node.count_subscribers('/car_vision/enable') > 0,
            timeout_sec=5.0,
        )
        self._spin_for(1.75)
        self.assertFalse(self.vision_enabled)
        self.assertEqual(
            self.node.count_subscribers('/mavros/odometry/out'), 0)
        self.assertEqual(
            self.node.count_subscribers('/mavros/estimator_status'), 0)

        low_rate_response = self._call_trigger('/mission/start')
        self.assertFalse(low_rate_response.success)
        self.assertIn('必须严格高于', low_rate_response.message)

        type(self).local_pose_publish_every_n_ticks = 1
        self._spin_for(1.25)

        response = self._call_trigger('/mission/start')
        self.assertTrue(response.success, response.message)
        self._spin_until(lambda: self.armed)
        self.assertEqual(self.mission_states[-1], 'TAKEOFF')

        auto_land_requests = self.mode_requests.count('AUTO.LAND')
        type(self).publish_local_pose = False
        self._spin_for(0.70)
        climb_after_pose_timeout = self.raw_commands[-1].position.z
        self._spin_for(0.30)
        self.assertGreater(
            self.raw_commands[-1].position.z, climb_after_pose_timeout)
        self.assertNotIn('LANDING', self.mission_states)
        self.assertEqual(
            self.mode_requests.count('AUTO.LAND'), auto_land_requests)
        type(self).publish_local_pose = True

        self._spin_until(lambda: 'HOVER' in self.mission_states)
        self.assertTrue(self.vision_enabled)
        self.assertGreaterEqual(self.pose_z, 1.10)
        self.assertLessEqual(self.pose_z, 1.20)
        self.assertAlmostEqual(
            self.raw_commands[-1].position.z, 1.20, places=3)

        self._spin_for(0.25)
        self.assertNotIn('GO_TO_SEARCH_POINT', self.mission_states)
        self._set_vision_ready(True)
        self._spin_until(lambda: 'VISION_FOLLOW' in self.mission_states)

        follow_start_x = self.pose_x
        self._spin_for(0.30)
        self.assertGreater(self.pose_x, follow_start_x)
        follow_command = self.raw_commands[-1]
        self.assertFalse(follow_command.type_mask & PositionTarget.IGNORE_PX)
        self.assertFalse(follow_command.type_mask & PositionTarget.IGNORE_PY)
        self.assertFalse(follow_command.type_mask & PositionTarget.IGNORE_PZ)
        self.assertAlmostEqual(follow_command.velocity.x, 0.0, places=3)
        self.assertAlmostEqual(follow_command.velocity.y, 0.0, places=3)

        type(self).target_grid = 12
        first_drop_event = len(self.mission_state_events)
        self._spin_until(
            lambda: any(
                state == 'DROP'
                for state, _ in self.mission_state_events[first_drop_event:]))
        drop_started_at = next(
            stamp for state, stamp
            in self.mission_state_events[first_drop_event:]
            if state == 'DROP')
        self._spin_for(0.15)
        self.assertFalse(any(
            state == 'RETURN_HOME'
            for state, _ in self.mission_state_events[first_drop_event:]))
        self._spin_until(
            lambda: any(
                state == 'RETURN_HOME'
                for state, _ in self.mission_state_events[first_drop_event:]))
        return_started_at = next(
            stamp for state, stamp
            in self.mission_state_events[first_drop_event:]
            if state == 'RETURN_HOME')
        self.assertGreaterEqual(return_started_at - drop_started_at, 0.25)
        self.assertEqual(self.drop_service_calls, 2)
        self._spin_until(lambda: 'FINISHED' in self.mission_states)
        for expected in (
            'TAKEOFF',
            'HOVER',
            'GO_TO_SEARCH_POINT',
            'ACQUIRE_TARGET',
            'VISION_FOLLOW',
            'DROP',
            'RETURN_HOME',
            'LANDING',
            'FINISHED',
        ):
            self.assertIn(expected, self.mission_states)
        self.assertFalse(self.vision_enabled)

        type(self).mode = 'POSCTL'
        type(self).armed = False
        type(self).pose_x = 0.0
        type(self).pose_y = 0.0
        type(self).pose_z = 0.0
        type(self).target_grid = 7
        type(self).mission_states = []
        type(self).mission_state_events = []
        type(self).raw_commands = []
        type(self).drop_behavior = 'success'
        type(self).drop_service_calls = 0
        self._set_vision_ready(False)
        self._spin_for(0.20)

        reset_response = self._call_trigger('/mission/reset')
        self.assertTrue(reset_response.success, reset_response.message)
        start_response = self._call_trigger('/mission/start')
        self.assertTrue(start_response.success, start_response.message)
        self._spin_until(lambda: 'HOVER' in self.mission_states)
        self._set_vision_ready(True)
        self._spin_until(lambda: 'VISION_FOLLOW' in self.mission_states)

        type(self).target_grid = 12
        success_drop_event = len(self.mission_state_events)
        self._spin_until(
            lambda: any(
                state == 'DROP'
                for state, _ in self.mission_state_events[success_drop_event:]))
        self._spin_until(
            lambda: any(
                state == 'RETURN_HOME'
                for state, _ in self.mission_state_events[success_drop_event:]))
        success_drop_started_at = next(
            stamp for state, stamp
            in self.mission_state_events[success_drop_event:]
            if state == 'DROP')
        success_return_started_at = next(
            stamp for state, stamp
            in self.mission_state_events[success_drop_event:]
            if state == 'RETURN_HOME')
        self.assertLess(success_return_started_at - success_drop_started_at, 0.30)
        self.assertEqual(self.drop_service_calls, 1)
        self._spin_until(lambda: 'FINISHED' in self.mission_states)

        type(self).mode = 'POSCTL'
        type(self).armed = False
        type(self).pose_x = 0.0
        type(self).pose_y = 0.0
        type(self).pose_z = 0.0
        type(self).target_grid = 7
        type(self).mission_states = []
        type(self).mission_state_events = []
        type(self).raw_commands = []
        type(self).drop_behavior = 'fail'
        type(self).drop_service_calls = 0
        self._set_vision_ready(False)
        self._spin_for(0.20)

        recovery_reset = self._call_trigger('/mission/reset')
        self.assertTrue(recovery_reset.success, recovery_reset.message)
        recovery_start = self._call_trigger('/mission/start')
        self.assertTrue(recovery_start.success, recovery_start.message)
        self._spin_until(lambda: 'HOVER' in self.mission_states)
        self._set_vision_ready(True)
        self._spin_until(lambda: 'VISION_FOLLOW' in self.mission_states)

        self._set_vision_ready(False)
        held_x = self.pose_x
        held_y = self.pose_y
        self._spin_for(0.15)
        self.assertNotIn('RETURN_HOME', self.mission_states)
        self.assertAlmostEqual(self.pose_x, held_x, places=3)
        self.assertAlmostEqual(self.pose_y, held_y, places=3)

        recovery_state_index = len(self.mission_states)
        self._set_vision_ready(True)
        self._spin_until(
            lambda: 'ACQUIRE_TARGET'
            in self.mission_states[recovery_state_index:])
        self._spin_until(
            lambda: 'VISION_FOLLOW'
            in self.mission_states[recovery_state_index:])

        self._set_vision_ready(False)
        self._spin_until(lambda: 'RETURN_HOME' in self.mission_states)
        self._spin_until(lambda: 'FINISHED' in self.mission_states)
        self.assertFalse(self.vision_enabled)

        type(self).mode = 'POSCTL'
        type(self).armed = False
        type(self).pose_x = 0.0
        type(self).pose_y = 0.0
        type(self).pose_z = 0.0
        type(self).mission_states = []
        type(self).mission_state_events = []
        type(self).raw_commands = []
        self._set_vision_ready(False)
        self._spin_for(0.20)

        timeout_reset = self._call_trigger('/mission/reset')
        self.assertTrue(timeout_reset.success, timeout_reset.message)
        timeout_start = self._call_trigger('/mission/start')
        self.assertTrue(timeout_start.success, timeout_start.message)
        self._spin_until(lambda: 'HOVER' in self.mission_states)
        self.assertTrue(self.vision_enabled)
        self._spin_until(lambda: 'LANDING' in self.mission_states)
        self._spin_until(lambda: 'FINISHED' in self.mission_states)
        self.assertFalse(self.vision_enabled)

        type(self).mode = 'POSCTL'
        type(self).armed = False
        type(self).mavros_connected = True
        type(self).publish_mavros_state = True
        type(self).pose_x = 0.0
        type(self).pose_y = 0.0
        type(self).pose_z = 0.0
        type(self).target_grid = 7
        type(self).mission_states = []
        type(self).mission_state_events = []
        type(self).raw_commands = []
        self._set_vision_ready(False)
        self._spin_for(0.20)

        disconnect_reset = self._call_trigger('/mission/reset')
        self.assertTrue(disconnect_reset.success, disconnect_reset.message)
        disconnect_start = self._call_trigger('/mission/start')
        self.assertTrue(disconnect_start.success, disconnect_start.message)
        self._spin_until(lambda: 'HOVER' in self.mission_states)
        self._set_vision_ready(True)
        self._spin_until(lambda: 'VISION_FOLLOW' in self.mission_states)

        # A stale state stream starts failing after state_timeout_s, then gets
        # the independent disconnect grace period before landing.
        type(self).publish_mavros_state = False
        self._spin_for(0.35)
        self.assertNotIn('LANDING', self.mission_states)
        self.assertEqual(self.mission_states[-1], 'VISION_FOLLOW')
        type(self).publish_mavros_state = True
        self._spin_for(0.15)
        self.assertNotIn('LANDING', self.mission_states)

        type(self).mavros_connected = False
        self._spin_for(0.20)
        self.assertNotIn('LANDING', self.mission_states)
        type(self).mavros_connected = True
        self._spin_for(0.15)
        self.assertNotIn('LANDING', self.mission_states)

        auto_land_requests = self.mode_requests.count('AUTO.LAND')
        type(self).mavros_connected = False
        self._spin_until(lambda: 'LANDING' in self.mission_states, timeout_sec=2.0)
        self._spin_for(0.15)
        self.assertEqual(
            self.mode_requests.count('AUTO.LAND'), auto_land_requests)

        type(self).mavros_connected = True
        self._spin_until(lambda: 'FINISHED' in self.mission_states)
        self.assertGreater(
            self.mode_requests.count('AUTO.LAND'), auto_land_requests)
