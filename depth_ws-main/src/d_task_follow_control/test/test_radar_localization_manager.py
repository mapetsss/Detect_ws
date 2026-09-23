from unittest.mock import Mock, patch

from diagnostic_msgs.msg import DiagnosticStatus
from nav_msgs.msg import Odometry
import rclpy
from rclpy.time import Time
from std_srvs.srv import Trigger

from d_task_follow_control.radar_localization_manager import (
    RadarLocalizationManager,
)


def _node():
    return RadarLocalizationManager()


def setup_module():
    rclpy.init()


def teardown_module():
    rclpy.shutdown()


@patch('d_task_follow_control.radar_localization_manager.subprocess.Popen')
def test_start_is_idempotent(mock_popen):
    process = Mock(pid=1234)
    process.poll.return_value = None
    mock_popen.return_value = process
    node = _node()
    node._detect_external = False
    node._publisher_count = Mock(return_value=0)
    try:
        first = node._start(Trigger.Request(), Trigger.Response())
        assert node._state == 'STARTING'
        node._publisher_count.return_value = 1
        node._monitor()
        second = node._start(Trigger.Request(), Trigger.Response())
        assert first.success
        assert second.success
        assert mock_popen.call_count == 1
        assert node._state == 'RUNNING'
    finally:
        with patch('os.killpg'):
            node.destroy_node()


@patch('d_task_follow_control.radar_localization_manager.subprocess.Popen')
def test_external_stack_is_never_spawned_or_stopped(mock_popen):
    node = _node()
    node._publisher_count = Mock(return_value=1)
    try:
        started = node._start(Trigger.Request(), Trigger.Response())
        assert started.success
        assert node._state == 'EXTERNAL'
        mock_popen.assert_not_called()

        stopped = node._stop(Trigger.Request(), Trigger.Response())
        assert stopped.success
        assert node._state == 'STOPPED'
        assert 'not stopped' in stopped.message
    finally:
        node.destroy_node()


@patch('d_task_follow_control.radar_localization_manager.subprocess.Popen')
def test_exited_process_becomes_failed(mock_popen):
    process = Mock(pid=1234)
    process.poll.return_value = 17
    mock_popen.return_value = process
    node = _node()
    node._detect_external = False
    node._publisher_count = Mock(return_value=0)
    try:
        assert node._start(Trigger.Request(), Trigger.Response()).success
        node._monitor()
        assert node._state == 'FAILED'
        assert node._process is None
    finally:
        node.destroy_node()


@patch('d_task_follow_control.radar_localization_manager.subprocess.Popen')
def test_duplicate_publishers_are_rejected(mock_popen):
    node = _node()
    node._publisher_count = Mock(return_value=2)
    try:
        response = node._start(Trigger.Request(), Trigger.Response())
        assert not response.success
        assert node._state == 'FAILED'
        assert 'expected one' in response.message
        mock_popen.assert_not_called()
    finally:
        node.destroy_node()


@patch('d_task_follow_control.radar_localization_manager.subprocess.Popen')
def test_autostart_uses_the_same_idempotent_start_path(mock_popen):
    process = Mock(pid=4321)
    process.poll.return_value = None
    mock_popen.return_value = process
    node = _node()
    node._publisher_count = Mock(return_value=0)
    try:
        node._autostart_once()
        assert node._state == 'STARTING'
        assert mock_popen.call_count == 1
    finally:
        with patch('os.killpg'):
            node.destroy_node()


def test_health_requires_all_metrics_and_reports_timeout():
    node = _node()
    node._publisher_count = Mock(return_value=1)
    try:
        node._state = 'EXTERNAL'
        node._last_receive_time = 99.95
        node._last_stamp_time = 99.95
        node._continuous_since = 99.0
        node._sample_valid = True
        node._stamp_monotonic = True
        node._quaternion_valid = True
        node._frame_id = 'camera_init'
        node._child_frame_id = 'body'
        node._receive_rate = 20.0
        node._stamp_rate = 20.0
        node._observed_max_gap = 0.05
        node._stable_time = 0.5

        level, _ = node._health(100.0, 1)
        assert level == DiagnosticStatus.OK

        level, detail = node._health(100.3, 1)
        assert level == DiagnosticStatus.STALE
        assert 'timeout' in detail

        node._last_receive_time = 100.29
        node._last_stamp_time = 100.29
        node._receive_rate = node._odom_min_rate
        level, detail = node._health(100.3, 1)
        assert level != DiagnosticStatus.OK
        assert 'rate insufficient' in detail
    finally:
        node.destroy_node()


def test_odometry_callback_rejects_duplicate_stamp_and_invalid_quaternion():
    node = _node()
    node._publisher_count = Mock(return_value=1)
    try:
        stamp = node.get_clock().now()
        message = Odometry()
        message.header.stamp = stamp.to_msg()
        message.header.frame_id = 'camera_init'
        message.child_frame_id = 'body'
        message.pose.pose.orientation.w = 1.0
        node._on_odometry(message)
        assert node._sample_valid

        node._on_odometry(message)
        assert not node._sample_valid
        assert node._duplicate_stamp_count == 1
        assert not node._stamp_monotonic

        newer = Odometry()
        newer.header.stamp = Time(
            nanoseconds=stamp.nanoseconds + 1_000_000,
            clock_type=node.get_clock().clock_type,
        ).to_msg()
        newer.header.frame_id = 'new_frame'
        newer.child_frame_id = 'body'
        newer.pose.pose.orientation.w = 0.0
        node._on_odometry(newer)
        assert not node._sample_valid
        assert not node._quaternion_valid
        assert node._frame_id == 'new_frame'
    finally:
        node.destroy_node()
