from time import perf_counter

import numpy as np
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import Bool

import car_vision.car_vision_node as car_vision_node


class FakeDepthSensor:

    def get_depth_scale(self):
        return 0.001


class FakeDevice:

    def first_depth_sensor(self):
        return FakeDepthSensor()

    def query_sensors(self):
        return []


class FakePipelineProfile:

    def get_device(self):
        return FakeDevice()

    def get_streams(self):
        return []


class FakeConfig:

    def enable_device(self, _serial_number):
        pass

    def enable_stream(self, *_args):
        pass


class FakeFrame:

    def __init__(self, data):
        self._data = data

    def get_data(self):
        return self._data


class FakeFrames:

    def __init__(self):
        self._color = FakeFrame(np.zeros((20, 20, 3), dtype=np.uint8))
        self._depth = FakeFrame(np.zeros((20, 20), dtype=np.uint16))

    def get_color_frame(self):
        return self._color

    def get_depth_frame(self):
        return self._depth


class FakeAlign:

    def process(self, frames):
        return frames


class FakePipeline:

    def __init__(self, fail_start=False):
        self.fail_start = fail_start
        self.frames = []
        self.start_count = 0
        self.stop_count = 0

    def start(self, _config):
        self.start_count += 1
        if self.fail_start:
            raise RuntimeError('simulated startup failure')
        return FakePipelineProfile()

    def stop(self):
        self.stop_count += 1

    def poll_for_frames(self):
        if not self.frames:
            return None
        return self.frames.pop(0)


@pytest.fixture
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


def bool_message(value):
    message = Bool()
    message.data = value
    return message


def install_fake_realsense(monkeypatch, pipelines):
    created = []

    def pipeline_factory():
        pipeline = pipelines[len(created)]
        created.append(pipeline)
        return pipeline

    monkeypatch.setattr(car_vision_node.rs, 'pipeline', pipeline_factory)
    monkeypatch.setattr(car_vision_node.rs, 'config', FakeConfig)
    monkeypatch.setattr(
        car_vision_node.rs, 'align', lambda _stream: FakeAlign())
    return created


def test_camera_opens_only_after_enable_and_ready_starts_on_frame_16(
    monkeypatch,
    ros_context,
):
    pipeline = FakePipeline()
    created = install_fake_realsense(monkeypatch, [pipeline])
    node = car_vision_node.CarVisionNode()
    try:
        assert created == []
        assert not node.pipeline_started
        assert not node.camera_ready
        assert node.ready_publisher.qos_profile.reliability \
            == ReliabilityPolicy.RELIABLE
        assert node.ready_publisher.qos_profile.durability \
            == DurabilityPolicy.TRANSIENT_LOCAL

        node._enable_callback(bool_message(True))
        assert created == [pipeline]
        assert pipeline.start_count == 1
        assert node.pipeline_started

        pipeline.frames.extend(FakeFrames() for _ in range(15))
        for _ in range(15):
            node._poll_camera()
        assert node.frame_counter == 15
        assert not node.camera_ready

        pipeline.frames.append(FakeFrames())
        node._poll_camera()
        assert node.frame_counter == 16
        assert node.camera_ready

        node._enable_callback(bool_message(False))
        assert not node.pipeline_started
        assert not node.camera_ready
        assert node.pipeline is None
        assert pipeline.stop_count == 1

        node._enable_callback(bool_message(False))
        assert pipeline.stop_count == 1
    finally:
        node.destroy_node()


def test_failed_start_retries_internally_and_duplicate_enable_is_idempotent(
    monkeypatch,
    ros_context,
):
    failed_pipeline = FakePipeline(fail_start=True)
    retry_pipeline = FakePipeline()
    no_frame_retry_pipeline = FakePipeline()
    created = install_fake_realsense(
        monkeypatch,
        [failed_pipeline, retry_pipeline, no_frame_retry_pipeline],
    )
    node = car_vision_node.CarVisionNode()
    try:
        node._enable_callback(bool_message(True))
        assert created == [failed_pipeline]
        assert node.enabled
        assert not node.pipeline_started
        assert not node.camera_ready

        node._enable_callback(bool_message(True))
        assert created == [failed_pipeline]

        node.next_pipeline_retry_time = perf_counter() - 0.1
        node._poll_camera()
        assert created == [failed_pipeline, retry_pipeline]
        assert retry_pipeline.start_count == 1
        assert node.pipeline_started
        assert not node.camera_ready

        node.last_frame_time = perf_counter() - 1.1
        node._poll_camera()
        assert not node.pipeline_started
        assert not node.camera_ready
        assert retry_pipeline.stop_count == 1

        node._enable_callback(bool_message(True))
        assert created == [failed_pipeline, retry_pipeline]

        node.next_pipeline_retry_time = perf_counter() - 0.1
        node._poll_camera()
        assert created == [
            failed_pipeline,
            retry_pipeline,
            no_frame_retry_pipeline,
        ]
        assert no_frame_retry_pipeline.start_count == 1
        assert node.pipeline_started
    finally:
        node.destroy_node()
