import math
import os
import signal
import subprocess
from collections import deque

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


class RadarLocalizationManager(Node):

    def __init__(self):
        super().__init__('radar_localization_manager')
        self.declare_parameter('command', [
            'ros2', 'launch', 'fast_lio', 'radar_localization.launch.py'
        ])
        self.declare_parameter('odometry_topic', '/Odometry')
        self.declare_parameter('detect_external_stack', True)
        self.declare_parameter('shutdown_timeout_s', 5.0)
        self.declare_parameter('autostart', True)
        self.declare_parameter('autostart_discovery_delay_s', 1.0)
        self.declare_parameter('monitor_rate_hz', 20.0)
        self.declare_parameter('radar_odom_timeout_s', 0.25)
        self.declare_parameter('radar_odom_min_rate_hz', 8.0)
        self.declare_parameter('radar_odom_rate_window_s', 3.0)
        self.declare_parameter('radar_odom_max_gap_s', 0.20)
        self.declare_parameter('radar_odom_max_age_s', 0.25)
        self.declare_parameter('radar_odom_future_tolerance_s', 0.05)
        self.declare_parameter('radar_stable_time_s', 3.0)
        self.declare_parameter('radar_quaternion_norm_tolerance', 0.05)

        self._command = list(self.get_parameter('command').value)
        self._odometry_topic = self.get_parameter('odometry_topic').value
        self._detect_external = bool(
            self.get_parameter('detect_external_stack').value)
        self._shutdown_timeout = max(
            0.1, float(self.get_parameter('shutdown_timeout_s').value))
        self._autostart = bool(self.get_parameter('autostart').value)
        self._autostart_delay = max(
            0.1,
            float(self.get_parameter('autostart_discovery_delay_s').value),
        )
        self._monitor_rate = max(
            5.0, float(self.get_parameter('monitor_rate_hz').value))
        self._odom_timeout = max(
            0.05, float(self.get_parameter('radar_odom_timeout_s').value))
        self._odom_min_rate = max(
            0.1, float(self.get_parameter('radar_odom_min_rate_hz').value))
        self._rate_window = max(
            0.5, float(self.get_parameter('radar_odom_rate_window_s').value))
        self._max_gap = max(
            0.02, float(self.get_parameter('radar_odom_max_gap_s').value))
        self._max_age = max(
            0.02, float(self.get_parameter('radar_odom_max_age_s').value))
        self._future_tolerance = max(
            0.0,
            float(
                self.get_parameter(
                    'radar_odom_future_tolerance_s').value),
        )
        self._stable_time = max(
            self._rate_window,
            float(self.get_parameter('radar_stable_time_s').value),
        )
        self._quaternion_tolerance = min(
            0.25,
            max(
                0.001,
                float(
                    self.get_parameter(
                        'radar_quaternion_norm_tolerance').value),
            ),
        )
        if not self._command or any(not item for item in self._command):
            raise ValueError('command must contain non-empty arguments')

        qos = rclpy.qos.QoSProfile(
            depth=1,
            reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
            durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._ready_pub = self.create_publisher(
            Bool, '/radar_localization/ready', qos)
        self._status_pub = self.create_publisher(
            String, '/radar_localization/status', qos)
        self._diagnostics_pub = self.create_publisher(
            DiagnosticArray, '/radar_localization/diagnostics', qos)
        self._odom_sub = self.create_subscription(
            Odometry,
            self._odometry_topic,
            self._on_odometry,
            rclpy.qos.qos_profile_sensor_data,
        )
        self._start_service = self.create_service(
            Trigger, '/radar_localization/start', self._start)
        self._stop_service = self.create_service(
            Trigger, '/radar_localization/stop', self._stop)

        self._process = None
        self._external = False
        self._state = 'STOPPED'
        self._detail = 'waiting for automatic startup'
        self._last_receive_time = None
        self._last_stamp_time = None
        self._continuous_since = None
        self._receive_times = deque()
        self._stamp_times = deque()
        self._sample_valid = False
        self._stamp_monotonic = True
        self._quaternion_valid = False
        self._frame_id = ''
        self._child_frame_id = ''
        self._receive_rate = 0.0
        self._stamp_rate = 0.0
        self._observed_max_gap = 0.0
        self._message_age = math.inf
        self._stamp_backwards_count = 0
        self._duplicate_stamp_count = 0
        self._receive_clock_jump_count = 0
        self._ever_ready = False

        self._monitor_timer = self.create_timer(
            1.0 / self._monitor_rate, self._monitor)
        self._autostart_timer = None
        if self._autostart:
            self._autostart_timer = self.create_timer(
                self._autostart_delay, self._autostart_once)
        self._publish_status()

    def _publisher_count(self):
        return self.count_publishers(self._odometry_topic)

    def _autostart_once(self):
        if self._autostart_timer is not None:
            self._autostart_timer.cancel()
        response = self._start(Trigger.Request(), Trigger.Response())
        if response.success:
            self.get_logger().info(
                f'automatic radar localization startup: {response.message}')
        else:
            self.get_logger().error(
                f'automatic radar localization startup failed: '
                f'{response.message}')

    def _start(self, _request, response):
        publisher_count = self._publisher_count()
        if publisher_count > 1:
            self._state = 'FAILED'
            self._detail = (
                f'{publisher_count} odometry publishers detected; expected one'
            )
            self._publish_status()
            response.success = False
            response.message = self._detail
            return response

        if self._process is not None and self._process.poll() is None:
            self._state = 'RUNNING' if publisher_count == 1 else 'STARTING'
            self._detail = (
                'radar localization process is already running; '
                f'odometry publishers={publisher_count}'
            )
            self._publish_status()
            response.success = True
            response.message = self._detail
            return response
        self._process = None

        if self._detect_external and publisher_count == 1:
            self._external = True
            self._state = 'EXTERNAL'
            self._detail = (
                'existing odometry publisher detected; no duplicate started')
            self._publish_status()
            response.success = True
            response.message = self._detail
            return response

        try:
            self._process = subprocess.Popen(
                self._command,
                start_new_session=True,
            )
        except (OSError, ValueError) as error:
            self._state = 'FAILED'
            self._detail = f'failed to start: {error}'
            self._publish_status()
            response.success = False
            response.message = self._detail
            return response

        self._external = False
        self._state = 'STARTING'
        self._detail = (
            f'process started with pid {self._process.pid}; '
            'waiting for healthy odometry'
        )
        self.get_logger().warn(self._detail)
        self._publish_status()
        response.success = True
        response.message = self._detail
        return response

    def _stop(self, _request, response):
        if self._external:
            self._external = False
            self._state = 'STOPPED'
            self._detail = 'external stack was not stopped by this manager'
            self._publish_status()
            response.success = True
            response.message = self._detail
            return response
        if self._process is None or self._process.poll() is not None:
            self._process = None
            self._state = 'STOPPED'
            self._detail = 'radar localization process is not running'
            self._publish_status()
            response.success = True
            response.message = self._detail
            return response

        self._terminate_process()
        response.success = True
        response.message = 'radar localization process stopped'
        return response

    def _terminate_process(self):
        process = self._process
        self._process = None
        if process is None or process.poll() is not None:
            return
        try:
            os.killpg(process.pid, signal.SIGINT)
            process.wait(timeout=self._shutdown_timeout)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            try:
                process.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=2.0)
        except ProcessLookupError:
            pass
        self._state = 'STOPPED'
        self._detail = 'managed process stopped'
        self._publish_status()

    @staticmethod
    def _finite_position(position):
        return all(math.isfinite(value) for value in (
            position.x, position.y, position.z))

    @staticmethod
    def _quaternion_norm(quaternion):
        return math.sqrt(
            quaternion.x * quaternion.x
            + quaternion.y * quaternion.y
            + quaternion.z * quaternion.z
            + quaternion.w * quaternion.w
        )

    def _on_odometry(self, message):
        receive_time = self.get_clock().now().nanoseconds / 1.0e9
        sample_time = Time.from_msg(
            message.header.stamp,
            clock_type=self.get_clock().clock_type,
        ).nanoseconds / 1.0e9
        valid = (
            self._finite_position(message.pose.pose.position)
            and sample_time > 0.0
        )
        quaternion_norm = self._quaternion_norm(
            message.pose.pose.orientation)
        self._quaternion_valid = (
            math.isfinite(quaternion_norm)
            and abs(quaternion_norm - 1.0) <= self._quaternion_tolerance
        )
        valid = valid and self._quaternion_valid

        self._message_age = (
            receive_time - sample_time if sample_time > 0.0 else math.inf)
        if (
            not math.isfinite(self._message_age)
            or self._message_age > self._max_age
            or self._message_age < -self._future_tolerance
        ):
            valid = False

        if self._last_receive_time is not None:
            receive_gap = receive_time - self._last_receive_time
            stamp_gap = sample_time - self._last_stamp_time
            if receive_gap < -1.0e-6:
                self._receive_clock_jump_count += 1
                self._receive_times.clear()
                self._stamp_times.clear()
                valid = False
            if receive_gap > self._max_gap:
                valid = False
            if stamp_gap < 0.0:
                self._stamp_backwards_count += 1
                self._stamp_monotonic = False
                valid = False
            elif stamp_gap <= 1.0e-9:
                self._duplicate_stamp_count += 1
                self._stamp_monotonic = False
                valid = False
            else:
                self._stamp_monotonic = True

        if not self._frame_id:
            self._frame_id = message.header.frame_id
        elif message.header.frame_id != self._frame_id:
            self._frame_id = message.header.frame_id
            valid = False
        if not self._child_frame_id:
            self._child_frame_id = message.child_frame_id
        elif message.child_frame_id != self._child_frame_id:
            self._child_frame_id = message.child_frame_id
            valid = False
        if not self._frame_id or not self._child_frame_id:
            valid = False

        self._receive_times.append(receive_time)
        self._stamp_times.append(sample_time)
        while (
            len(self._receive_times) >= 2
            and receive_time - self._receive_times[0] > self._rate_window
        ):
            self._receive_times.popleft()
            self._stamp_times.popleft()
        self._update_metrics()

        self._last_receive_time = receive_time
        self._last_stamp_time = sample_time
        self._sample_valid = valid
        if not valid:
            self._continuous_since = None
        elif self._continuous_since is None:
            self._continuous_since = receive_time

    def _update_metrics(self):
        self._receive_rate = 0.0
        self._stamp_rate = 0.0
        self._observed_max_gap = 0.0
        if len(self._receive_times) < 2:
            return
        receive_span = self._receive_times[-1] - self._receive_times[0]
        stamp_span = self._stamp_times[-1] - self._stamp_times[0]
        if receive_span > 0.0:
            self._receive_rate = (
                (len(self._receive_times) - 1) / receive_span)
        if stamp_span > 0.0:
            self._stamp_rate = (len(self._stamp_times) - 1) / stamp_span
        self._observed_max_gap = max(
            self._receive_times[index] - self._receive_times[index - 1]
            for index in range(1, len(self._receive_times))
        )

    def _health(self, now_seconds, publisher_count):
        if self._state == 'FAILED':
            return DiagnosticStatus.ERROR, self._detail
        if publisher_count > 1:
            return (
                DiagnosticStatus.ERROR,
                f'{publisher_count} odometry publishers detected; expected one',
            )
        if self._state not in ('RUNNING', 'EXTERNAL'):
            return DiagnosticStatus.WARN, self._detail
        if publisher_count != 1:
            return DiagnosticStatus.WARN, 'waiting for one odometry publisher'
        if self._last_receive_time is None:
            return DiagnosticStatus.WARN, 'waiting for first odometry sample'

        receive_age = now_seconds - self._last_receive_time
        self._message_age = now_seconds - self._last_stamp_time
        if receive_age > self._odom_timeout:
            return (
                DiagnosticStatus.STALE,
                f'odometry receive timeout age={receive_age:.3f} s',
            )
        if (
            not math.isfinite(self._message_age)
            or self._message_age > self._max_age
            or self._message_age < -self._future_tolerance
        ):
            return (
                DiagnosticStatus.STALE,
                f'odometry stamp age invalid age={self._message_age:.3f} s',
            )
        if (
            not self._sample_valid
            or not self._stamp_monotonic
            or not self._quaternion_valid
        ):
            level = (
                DiagnosticStatus.ERROR
                if self._ever_ready else DiagnosticStatus.WARN)
            return level, 'odometry data, stamp, or quaternion is invalid'
        if not self._frame_id or not self._child_frame_id:
            return DiagnosticStatus.WARN, 'odometry frame identifiers are empty'
        if (
            self._receive_rate <= self._odom_min_rate
            or self._stamp_rate <= self._odom_min_rate
        ):
            level = (
                DiagnosticStatus.ERROR
                if self._ever_ready else DiagnosticStatus.WARN)
            return (
                level,
                'odometry rate insufficient '
                f'receive={self._receive_rate:.2f} Hz '
                f'stamp={self._stamp_rate:.2f} Hz; '
                f'must exceed {self._odom_min_rate:.2f} Hz',
            )
        if self._observed_max_gap > self._max_gap:
            level = (
                DiagnosticStatus.ERROR
                if self._ever_ready else DiagnosticStatus.WARN)
            return (
                level,
                f'odometry max gap {self._observed_max_gap:.3f} s '
                f'exceeds {self._max_gap:.3f} s',
            )
        if (
            self._continuous_since is None
            or now_seconds - self._continuous_since < self._stable_time
        ):
            return (
                DiagnosticStatus.WARN,
                f'odometry has not been continuously stable for '
                f'{self._stable_time:.2f} s',
            )
        return DiagnosticStatus.OK, 'radar localization is healthy'

    def _monitor(self):
        publisher_count = self._publisher_count()
        if publisher_count > 1:
            if self._process is not None and self._process.poll() is None:
                self._terminate_process()
            self._external = False
            self._state = 'FAILED'
            self._detail = (
                f'{publisher_count} odometry publishers detected; '
                'managed stack stopped to prevent duplicate input'
            )
            self.get_logger().error(self._detail)
            self._publish_status()
            return

        if self._process is not None:
            return_code = self._process.poll()
            if return_code is not None:
                self._process = None
                self._state = 'FAILED'
                self._detail = f'process exited with code {return_code}'
                self.get_logger().error(self._detail)
            elif publisher_count == 1:
                self._state = 'RUNNING'
                self._detail = (
                    f'process pid {self._process.pid}; one odometry publisher'
                )
            else:
                self._state = 'STARTING'
                self._detail = (
                    f'process pid {self._process.pid}; '
                    'waiting for odometry publisher'
                )
        elif self._external:
            if publisher_count == 1:
                self._state = 'EXTERNAL'
                self._detail = 'one external odometry publisher detected'
            else:
                self._external = False
                self._state = 'STOPPED'
                self._detail = 'external odometry publisher disappeared'
        self._publish_status()

    @staticmethod
    def _diagnostic_value(key, value):
        item = KeyValue()
        item.key = key
        item.value = str(value)
        return item

    def _publish_status(self):
        if not rclpy.ok():
            return
        stamp = self.get_clock().now()
        now_seconds = stamp.nanoseconds / 1.0e9
        publisher_count = self._publisher_count()
        level, health_detail = self._health(now_seconds, publisher_count)
        ready = level == DiagnosticStatus.OK
        self._ever_ready = self._ever_ready or ready

        ready_message = Bool()
        ready_message.data = ready
        self._ready_pub.publish(ready_message)

        diagnostic = DiagnosticStatus()
        diagnostic.level = level
        diagnostic.name = 'radar_localization'
        diagnostic.message = health_detail
        diagnostic.hardware_id = 'livox_fast_lio'
        diagnostic.values = [
            self._diagnostic_value('state', self._state),
            self._diagnostic_value('publisher_count', publisher_count),
            self._diagnostic_value(
                'receive_rate_hz', f'{self._receive_rate:.6f}'),
            self._diagnostic_value(
                'stamp_rate_hz', f'{self._stamp_rate:.6f}'),
            self._diagnostic_value(
                'message_age_ms', f'{self._message_age * 1000.0:.6f}'),
            self._diagnostic_value(
                'max_gap_ms', f'{self._observed_max_gap * 1000.0:.6f}'),
            self._diagnostic_value(
                'stamp_monotonic', str(self._stamp_monotonic).lower()),
            self._diagnostic_value(
                'quaternion_valid', str(self._quaternion_valid).lower()),
            self._diagnostic_value(
                'stamp_backwards_count', self._stamp_backwards_count),
            self._diagnostic_value(
                'duplicate_stamp_count', self._duplicate_stamp_count),
            self._diagnostic_value(
                'receive_clock_jump_count',
                self._receive_clock_jump_count),
            self._diagnostic_value('frame_id', self._frame_id),
            self._diagnostic_value('child_frame_id', self._child_frame_id),
        ]
        diagnostics = DiagnosticArray()
        diagnostics.header.stamp = stamp.to_msg()
        diagnostics.status = [diagnostic]
        self._diagnostics_pub.publish(diagnostics)

        status = String()
        status.data = (
            f'state={self._state} ready={str(ready).lower()} '
            f'publishers={publisher_count} '
            f'receive_rate_hz={self._receive_rate:.3f} '
            f'stamp_rate_hz={self._stamp_rate:.3f} '
            f'message_age_ms={self._message_age * 1000.0:.3f} '
            f'max_gap_ms={self._observed_max_gap * 1000.0:.3f} '
            f'detail="{health_detail}"'
        )
        self._status_pub.publish(status)

    def destroy_node(self):
        if self._autostart_timer is not None:
            self._autostart_timer.cancel()
        self._terminate_process()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RadarLocalizationManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
