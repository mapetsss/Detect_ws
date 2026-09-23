import numpy as np

from car_vision.detector import CarDetector, DetectorConfig


def test_detection_center_is_bbox_geometric_center():
    depth_m = np.full((100, 100), 1.20, dtype=np.float32)
    depth_m[30:70, 20:60] = 1.00

    detector = CarDetector(DetectorConfig(
        min_valid_ground_pixels=10,
        min_depth_m=0.80,
        max_depth_m=1.30,
        min_height_m=0.10,
        max_height_m=0.30,
        depth_open_kernel=1,
        depth_close_kernel=1,
        depth_component_min_area_ratio=0.001,
    ))

    result = detector.detect(depth_m)

    assert result is not None
    bbox_x, bbox_y, bbox_width, bbox_height = result.bbox
    assert result.center == (
        bbox_x + bbox_width / 2.0,
        bbox_y + bbox_height / 2.0,
    )
