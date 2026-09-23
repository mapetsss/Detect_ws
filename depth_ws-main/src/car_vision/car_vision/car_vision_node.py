"""直接采集 D435，使用深度图定位小车并保留 RGB 调试画面。"""

from math import nan
from time import perf_counter
from typing import Optional, Tuple

import cv2
import numpy as np
import pyrealsense2 as rs
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from car_vision_msgs.msg import CarTarget
from std_msgs.msg import Bool

from car_vision.detector import CarDetector, DetectorConfig, DetectionResult
from car_vision.zone_grid import (
    GRID_SIZE,
    ZONE_TABLE,
    zone_from_pixel,
)


class CarVisionNode(Node):
    """使用 pyrealsense2 独占打开 D435 并发布定位结果。"""

    def __init__(self) -> None:
        super().__init__('car_vision')

        self.declare_parameter('serial_number', '')
        self.declare_parameter('depth_width', 640)
        self.declare_parameter('depth_height', 480)
        self.declare_parameter('color_width', 640)
        self.declare_parameter('color_height', 480)
        self.declare_parameter('camera_fps', 15)
        self.declare_parameter('warmup_frames', 15)
        self.declare_parameter('process_every_n_frames', 1)
        self.declare_parameter('enabled_on_start', False)
        self.declare_parameter('image_rotation_degrees', 0)
        self.declare_parameter('center_ema_alpha', 0.45)
        self.declare_parameter('zone_stable_frames', 2)
        self.declare_parameter('show_opencv_window', False)
        self.declare_parameter('target_frame_id', 'd435_depth_optical_frame')
        self.declare_parameter('pipeline_retry_s', 1.0)

        defaults = DetectorConfig()
        for name, value in vars(defaults).items():
            self.declare_parameter(name, value)

        detector_values = {
            name: self.get_parameter(name).value
            for name in vars(defaults)
        }
        self.detector = CarDetector(DetectorConfig(**detector_values))
        self.enabled = bool(self.get_parameter('enabled_on_start').value)
        self.rotation_degrees = int(
            self.get_parameter('image_rotation_degrees').value
        )
        if self.rotation_degrees not in (0, 90, 180, 270):
            raise ValueError(
                '图像旋转角度 only 0 90 180 270'
            )

        self.ema_alpha = min(
            1.0,
            max(
                0.01,
                float(self.get_parameter('center_ema_alpha').value),
            ),
        )
        self.zone_stable_frames = max(
            1,
            int(self.get_parameter('zone_stable_frames').value),
        )
        self.warmup_frames = max(
            0,
            int(self.get_parameter('warmup_frames').value),
        )
        self.process_every_n_frames = max(
            1,
            int(self.get_parameter('process_every_n_frames').value),
        )
        self.show_window = bool(
            self.get_parameter('show_opencv_window').value
        )
        self.target_frame_id = str(
            self.get_parameter('target_frame_id').value
        )
        self.pipeline_retry_s = max(
            0.1,
            float(self.get_parameter('pipeline_retry_s').value),
        )

        self.filtered_center: Optional[Tuple[float, float]] = None
        self.candidate_zone = -1
        self.candidate_zone_count = 0
        self.confirmed_zone = -1
        self.frame_counter = 0
        self.last_camera_error_time = 0.0
        self.last_frame_time = 0.0
        self.next_pipeline_retry_time = 0.0
        self.pipeline_started = False
        self.camera_ready = False
        self.pipeline = None
        self.pipeline_profile = None
        self.depth_to_color = None
        self.depth_scale = 0.0

        self.target_publisher = self.create_publisher(
            CarTarget,
            '~/target',
            10,
        )
        self.enable_subscription = self.create_subscription(
            Bool,
            '~/enable',
            self._enable_callback,
            10,
        )
        ready_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.ready_publisher = self.create_publisher(
            Bool,
            '~/ready',
            ready_qos,
        )
        self.poll_timer = self.create_timer(0.001, self._poll_camera)
        self._set_camera_ready(False, force=True)

        if self.enabled:
            self._start_pipeline()
        else:
            self.get_logger().info('视觉节点已启动，D435 等待悬停启用信号')

    def _start_pipeline(self) -> bool:
        if self.pipeline_started:
            return True

        pipeline = None
        try:
            pipeline = rs.pipeline()
            pipeline_config = rs.config()
            serial_number = str(
                self.get_parameter('serial_number').value
            ).strip()
            if serial_number:
                pipeline_config.enable_device(serial_number)

            camera_fps = int(self.get_parameter('camera_fps').value)
            pipeline_config.enable_stream(
                rs.stream.depth,
                int(self.get_parameter('depth_width').value),
                int(self.get_parameter('depth_height').value),
                rs.format.z16,
                camera_fps,
            )
            pipeline_config.enable_stream(
                rs.stream.color,
                int(self.get_parameter('color_width').value),
                int(self.get_parameter('color_height').value),
                rs.format.bgr8,
                camera_fps,
            )
            pipeline_profile = pipeline.start(pipeline_config)
            depth_sensor = pipeline_profile.get_device().first_depth_sensor()
            depth_scale = float(depth_sensor.get_depth_scale())
        except RuntimeError as error:
            if pipeline is not None:
                try:
                    pipeline.stop()
                except RuntimeError:
                    pass
            self._set_camera_ready(False)
            self._report_camera_error(
                '无法直接打开 D435，检查占用、连接和供电。'
                f'错误：{error}'
            )
            self.next_pipeline_retry_time = (
                perf_counter() + self.pipeline_retry_s
            )
            return False

        self.pipeline = pipeline
        self.pipeline_profile = pipeline_profile
        self.depth_scale = depth_scale
        self.depth_to_color = rs.align(rs.stream.color)
        self.pipeline_started = True
        self.frame_counter = 0
        self.last_frame_time = perf_counter()
        self.next_pipeline_retry_time = 0.0
        self._reset_tracking()
        self._set_camera_ready(False)
        try:
            self._limit_sdk_frame_queues()
            self._log_active_profiles()
        except RuntimeError as error:
            self.get_logger().warning(
                f'无法读取或调整 D435 活动流配置：{error}'
            )
        self.get_logger().info(
            f'D435 已打开，丢弃前 {self.warmup_frames} 帧进行预热'
        )
        return True

    def _stop_pipeline(self) -> None:
        self._set_camera_ready(False)
        if self.pipeline_started and self.pipeline is not None:
            try:
                self.pipeline.stop()
            except RuntimeError:
                pass
        self.pipeline_started = False
        self.pipeline = None
        self.pipeline_profile = None
        self.depth_to_color = None
        self.depth_scale = 0.0
        self.frame_counter = 0
        self.last_frame_time = 0.0
        if self.enabled:
            self.next_pipeline_retry_time = (
                perf_counter() + self.pipeline_retry_s
            )
        else:
            self.next_pipeline_retry_time = 0.0
        self._reset_tracking()

    def _set_camera_ready(self, ready: bool, force: bool = False) -> None:
        if not force and ready == self.camera_ready:
            return
        self.camera_ready = ready
        message = Bool()
        message.data = ready
        self.ready_publisher.publish(message)

    def _limit_sdk_frame_queues(self) -> None:
        device = self.pipeline_profile.get_device()
        for sensor in device.query_sensors():
            try:
                if sensor.supports(rs.option.frames_queue_size):
                    sensor.set_option(rs.option.frames_queue_size, 1.0)
            except RuntimeError as error:
                self.get_logger().warning(
                    f'无法把 SDK 帧队列设为 1：{error}'
                )

    def _log_active_profiles(self) -> None:
        active_profiles = []
        for stream_profile in self.pipeline_profile.get_streams():
            video_profile = stream_profile.as_video_stream_profile()
            active_profiles.append(
                f'{stream_profile.stream_type()} '
                f'{video_profile.width()}x{video_profile.height()}'
                f'@{video_profile.fps()}'
            )
        self.get_logger().info(
            '直接采集配置：' + '，'.join(active_profiles)
        )

    def _enable_callback(self, message: Bool) -> None:
        new_state = bool(message.data)
        if new_state == self.enabled:
            return
        self.enabled = new_state
        self._reset_tracking()
        if self.enabled:
            if self._start_pipeline():
                self.get_logger().info(
                    '视觉检测已通过 /car_vision/enable 开启，等待相机预热'
                )
            else:
                self._publish_invalid()
            return

        was_started = self.pipeline_started
        self._stop_pipeline()
        self._publish_invalid()
        if was_started:
            self.get_logger().info(
                '视觉检测已关闭，D435 pipeline 已释放'
            )

    def _poll_camera(self) -> None:
        if not self.pipeline_started or self.pipeline is None:
            if (
                self.enabled
                and perf_counter() >= self.next_pipeline_retry_time
            ):
                self._start_pipeline()
            return
        try:
            frames = self.pipeline.poll_for_frames()
        except RuntimeError as error:
            self._report_camera_error(f'D435 取帧失败：{error}')
            if self.enabled:
                self._publish_invalid()
            self._stop_pipeline()
            return

        if not frames:
            if perf_counter() - self.last_frame_time >= 1.0:
                self._report_camera_error('D435 连续 1 秒未取得视频帧')
                if self.enabled:
                    self._publish_invalid()
                self._stop_pipeline()
            return

        self.last_frame_time = perf_counter()
        self.frame_counter += 1
        if self.frame_counter <= self.warmup_frames:
            return
        if not self.enabled:
            return
        if self.frame_counter % self.process_every_n_frames != 0:
            return

        try:
            aligned_frames = self.depth_to_color.process(frames)
        except RuntimeError as error:
            self._report_camera_error(f'深度对齐失败：{error}')
            self._publish_invalid()
            self._stop_pipeline()
            return

        color_frame = aligned_frames.get_color_frame()
        depth_frame = aligned_frames.get_depth_frame()
        if not color_frame or not depth_frame:
            self._set_camera_ready(False)
            self._report_camera_error('未同时取得彩色帧和对齐深度帧')
            self._publish_invalid()
            return

        self._set_camera_ready(True)

        color_bgr = np.asanyarray(color_frame.get_data())
        depth_raw = np.asanyarray(depth_frame.get_data())
        depth_m = depth_raw.astype(np.float32) * self.depth_scale
        color_bgr, depth_m = self._rotate_pair(color_bgr, depth_m)

        try:
            result = self.detector.detect(depth_m)
        except ValueError as error:
            self.get_logger().error(f'检测输入无效：{error}')
            self._reset_tracking()
            self._publish_invalid()
            return

        if result is None:
            self._reset_tracking()
            self._publish_invalid()
            if self.show_window:
                self._show_debug(self._draw_debug(color_bgr, None, -1))
        else:
            self._publish_detection(color_bgr, result)

    def _publish_detection(
        self,
        color_bgr: np.ndarray,
        result: DetectionResult,
    ) -> None:
        filtered_u, filtered_v = self._filter_center(result.center)
        result.center = (filtered_u, filtered_v)
        height, width = color_bgr.shape[:2]
        raw_zone = zone_from_pixel(filtered_u, filtered_v, width, height)
        zone = self._confirm_zone(raw_zone)
        self.target_publisher.publish(
            self._make_target_message(
                valid=zone >= 0,
                grid_id=zone,
                error_u_px=filtered_u - width / 2.0,
                error_v_px=filtered_v - height / 2.0,
                target_depth_m=result.depth_m,
                target_height_m=result.height_m,
                confidence=result.confidence,
            )
        )

        if self.show_window:
            self._show_debug(self._draw_debug(color_bgr, result, zone))

    def _report_camera_error(self, message: str) -> None:
        now = perf_counter()
        if now - self.last_camera_error_time >= 1.0:
            self.get_logger().error(message)
            self.last_camera_error_time = now

    def _reset_tracking(self) -> None:
        self.filtered_center = None
        self.candidate_zone = -1
        self.candidate_zone_count = 0
        self.confirmed_zone = -1

    def _rotate_pair(
        self,
        color_bgr: np.ndarray,
        depth_m: np.ndarray,
    ) -> Tuple[np.ndarray, np.ndarray]:
        if self.rotation_degrees == 0:
            return color_bgr, depth_m
        if self.rotation_degrees == 90:
            rotation = cv2.ROTATE_90_CLOCKWISE
        elif self.rotation_degrees == 180:
            rotation = cv2.ROTATE_180
        else:
            rotation = cv2.ROTATE_90_COUNTERCLOCKWISE
        return cv2.rotate(color_bgr, rotation), cv2.rotate(depth_m, rotation)

    def _filter_center(
        self,
        center: Tuple[float, float],
    ) -> Tuple[float, float]:
        if self.filtered_center is None:
            self.filtered_center = center
            return center
        previous_u, previous_v = self.filtered_center
        current_u, current_v = center
        alpha = self.ema_alpha
        self.filtered_center = (
            alpha * current_u + (1.0 - alpha) * previous_u,
            alpha * current_v + (1.0 - alpha) * previous_v,
        )
        return self.filtered_center

    def _confirm_zone(self, raw_zone: int) -> int:
        if raw_zone != self.candidate_zone:
            self.candidate_zone = raw_zone
            self.candidate_zone_count = 1
        else:
            self.candidate_zone_count += 1

        if self.candidate_zone_count >= self.zone_stable_frames:
            self.confirmed_zone = self.candidate_zone
        return self.confirmed_zone

    def _make_target_message(
        self,
        *,
        valid: bool,
        grid_id: int,
        error_u_px: float,
        error_v_px: float,
        target_depth_m: float,
        target_height_m: float,
        confidence: float,
    ) -> CarTarget:
        message = CarTarget()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.target_frame_id
        message.valid = bool(valid)
        message.grid_id = int(grid_id)
        message.error_u_px = float(error_u_px)
        message.error_v_px = float(error_v_px)
        message.target_depth_m = float(target_depth_m)
        message.target_height_m = float(target_height_m)
        message.confidence = float(confidence)
        return message

    def _publish_invalid(self) -> None:
        self.target_publisher.publish(
            self._make_target_message(
                valid=False,
                grid_id=-1,
                error_u_px=nan,
                error_v_px=nan,
                target_depth_m=nan,
                target_height_m=nan,
                confidence=0.0,
            )
        )

    def _show_debug(self, debug_image: np.ndarray) -> None:
        try:
            cv2.imshow('D435 小车定位', debug_image)
            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord('q')):
                rclpy.shutdown()
        except cv2.error as error:
            self.get_logger().error(
                f'OpenCV 窗口打开失败，自动关闭本地显示：{error}'
            )
            self.show_window = False

    @staticmethod
    def _draw_debug(
        color_bgr: np.ndarray,
        result: Optional[DetectionResult],
        zone: int,
    ) -> np.ndarray:
        debug = color_bgr.copy()
        height, width = debug.shape[:2]

        if result is not None:
            overlay = np.zeros_like(debug)
            overlay[result.elevated_mask > 0] = (255, 0, 255)
            debug = cv2.addWeighted(debug, 1.0, overlay, 0.35, 0.0)
            x, y, box_width, box_height = result.bbox
            cv2.rectangle(
                debug,
                (x, y),
                (x + box_width, y + box_height),
                (0, 255, 0),
                2,
            )

        for column in range(1, GRID_SIZE):
            x = int(round(width * column / float(GRID_SIZE)))
            cv2.line(debug, (x, 0), (x, height - 1), (255, 180, 0), 1)
        for row in range(1, GRID_SIZE):
            y = int(round(height * row / float(GRID_SIZE)))
            cv2.line(debug, (0, y), (width - 1, y), (255, 180, 0), 1)

        for row in range(GRID_SIZE):
            for column in range(GRID_SIZE):
                label_x = (
                    int(width * column / float(GRID_SIZE)) + 8
                )
                label_y = (
                    int(height * row / float(GRID_SIZE)) + 22
                )
                cv2.putText(
                    debug,
                    str(ZONE_TABLE[row][column]),
                    (label_x, label_y),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (255, 180, 0),
                    1,
                    cv2.LINE_AA,
                )

        if result is not None:
            center_u = int(round(result.center[0]))
            center_v = int(round(result.center[1]))
            cv2.drawMarker(
                debug,
                (center_u, center_v),
                (0, 0, 255),
                cv2.MARKER_CROSS,
                24,
                2,
            )
            text = (
                f'zone={zone} depth={result.depth_m:.2f}m '
                f'height={result.height_m:.2f}m'
            )
        else:
            text = 'zone=-1 target lost'
        cv2.putText(
            debug,
            text,
            (10, height - 12),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (0, 255, 255),
            2,
            cv2.LINE_AA,
        )
        return debug

    def destroy_node(self):
        self._stop_pipeline()
        cv2.destroyAllWindows()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = CarVisionNode()
        rclpy.spin(node)
    except (RuntimeError, ValueError) as error:
        if node is not None:
            node.get_logger().fatal(str(error))
        else:
            print(f'D435 小车定位启动失败：{error}')
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
