import math

import pytest

from car_vision.zone_grid import zone_from_pixel


@pytest.mark.parametrize(
    ('u', 'v', 'expected'),
    [
        (0.0, 0.0, 0),
        (127.9, 95.9, 0),
        (128.0, 96.0, 6),
        (256.0, 192.0, 12),
        (383.9, 287.9, 12),
        (639.9, 479.9, 24),
        (512.0, 0.0, 4),
        (0.0, 384.0, 20),
    ],
)
def test_zone_from_pixel_uses_row_major_five_by_five(u, v, expected):
    assert zone_from_pixel(u, v, 640, 480) == expected


@pytest.mark.parametrize(
    ('u', 'v', 'width', 'height'),
    [
        (-0.1, 0.0, 640, 480),
        (640.0, 0.0, 640, 480),
        (0.0, 480.0, 640, 480),
        (math.nan, 10.0, 640, 480),
        (10.0, math.nan, 640, 480),
        (0.0, 0.0, 0, 480),
    ],
)
def test_zone_from_pixel_rejects_invalid_coordinates(u, v, width, height):
    assert zone_from_pixel(u, v, width, height) == -1
