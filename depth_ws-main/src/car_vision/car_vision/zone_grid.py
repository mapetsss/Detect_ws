"""图像像素坐标与指定 25 分区编号之间的映射。"""

from typing import Tuple


GRID_SIZE = 5

ZONE_TABLE = (
    (0, 1, 2, 3, 4),
    (5, 6, 7, 8, 9),
    (10, 11, 12, 13, 14),
    (15, 16, 17, 18, 19),
    (20, 21, 22, 23, 24),
)


def zone_from_pixel(
    u: float,
    v: float,
    image_width: int,
    image_height: int,
) -> int:
    """返回像素所在的分区编号，点位于画面外时返回 -1。"""
    if image_width <= 0 or image_height <= 0:
        return -1
    if not (0.0 <= u < float(image_width) and 0.0 <= v < float(image_height)):
        return -1

    column = min(
        GRID_SIZE - 1,
        int(GRID_SIZE * u / image_width),
    )
    row = min(
        GRID_SIZE - 1,
        int(GRID_SIZE * v / image_height),
    )
    return ZONE_TABLE[row][column]


def normalized_offsets(
    u: float,
    v: float,
    image_width: int,
    image_height: int,
) -> Tuple[float, float]:
    """返回归一化的向右偏移和向前偏移，取值范围为 [-1, 1]。"""
    half_width = image_width / 2.0
    half_height = image_height / 2.0
    x_right = (u - half_width) / half_width
    y_front = (half_height - v) / half_height
    return x_right, y_front
