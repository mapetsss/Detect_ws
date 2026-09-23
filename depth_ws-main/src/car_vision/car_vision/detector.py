"""只根据深度图检测相对地面凸起的小车。"""

from dataclasses import dataclass
from typing import Dict, Optional, Tuple

import cv2
import numpy as np


@dataclass
class DetectorConfig:
    min_valid_ground_pixels: int = 120
    min_depth_m: float = 0.25
    max_depth_m: float = 2.50
    min_height_m: float = 0.035
    max_height_m: float = 0.50
    depth_open_kernel: int = 3
    depth_close_kernel: int = 9
    depth_component_min_area_ratio: float = 0.0015


@dataclass
class DetectionResult:
    center: Tuple[float, float]
    depth_m: float
    height_m: float
    confidence: float
    bbox: Tuple[int, int, int, int]
    elevated_mask: np.ndarray


def _odd_kernel(value: int) -> int:
    value = max(1, int(value))
    return value if value % 2 == 1 else value + 1


def _morphological_cleanup(
    mask: np.ndarray,
    open_size: int,
    close_size: int,
) -> np.ndarray:
    cleaned = mask
    if open_size > 1:
        kernel = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE,
            (_odd_kernel(open_size), _odd_kernel(open_size)),
        )
        cleaned = cv2.morphologyEx(cleaned, cv2.MORPH_OPEN, kernel)
    if close_size > 1:
        kernel = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE,
            (_odd_kernel(close_size), _odd_kernel(close_size)),
        )
        cleaned = cv2.morphologyEx(cleaned, cv2.MORPH_CLOSE, kernel)
    return cleaned


class CarDetector:
    """拟合地面深度面并检测连续凸起区域。"""

    def __init__(self, config: Optional[DetectorConfig] = None) -> None:
        self.config = config or DetectorConfig()
        self._coordinate_cache: Dict[
            Tuple[int, int],
            Tuple[np.ndarray, np.ndarray],
        ] = {}

    def detect(
        self,
        depth_m: np.ndarray,
    ) -> Optional[DetectionResult]:
        if depth_m.ndim != 2:
            raise ValueError('深度图必须是二维数组')

        config = self.config
        image_height, image_width = depth_m.shape
        frame_area = float(image_height * image_width)
        valid_depth = (
            np.isfinite(depth_m)
            & (depth_m >= config.min_depth_m)
            & (depth_m <= config.max_depth_m)
        )
        if np.count_nonzero(valid_depth) < config.min_valid_ground_pixels:
            return None

        ground_depth = self._fit_ground_plane(depth_m, valid_depth)
        if ground_depth is None:
            return None

        height_map = ground_depth - depth_m
        elevated = (
            valid_depth
            & (height_map >= config.min_height_m)
            & (height_map <= config.max_height_m)
        )
        elevated_mask = elevated.astype(np.uint8) * 255
        elevated_mask = _morphological_cleanup(
            elevated_mask,
            config.depth_open_kernel,
            config.depth_close_kernel,
        )

        component_count, labels, stats, _centroids = (
            cv2.connectedComponentsWithStats(elevated_mask, connectivity=8)
        )
        minimum_component_area = (
            config.depth_component_min_area_ratio * frame_area
        )
        best_result = None
        best_rank = -1.0

        for component_index in range(1, component_count):
            component_area = float(
                stats[component_index, cv2.CC_STAT_AREA]
            )
            if component_area < minimum_component_area:
                continue

            component = labels == component_index
            component_depth = depth_m[component & valid_depth]
            component_ground = ground_depth[component & valid_depth]
            if component_depth.size == 0:
                continue

            target_depth = float(np.median(component_depth))
            target_height = float(
                np.median(component_ground - component_depth)
            )
            if not (
                config.min_height_m
                <= target_height
                <= config.max_height_m
            ):
                continue

            area_score = min(
                1.0,
                component_area / max(frame_area * 0.035, 1.0),
            )
            height_span = max(
                config.max_height_m - config.min_height_m,
                1e-6,
            )
            height_score = min(
                1.0,
                max(
                    0.0,
                    (target_height - config.min_height_m) / height_span,
                ),
            )
            confidence = 0.80 * area_score + 0.20 * height_score
            rank = component_area * (0.75 + 0.25 * confidence)
            if rank <= best_rank:
                continue

            selected_mask = np.zeros_like(elevated_mask)
            selected_mask[component] = 255
            left = int(stats[component_index, cv2.CC_STAT_LEFT])
            top = int(stats[component_index, cv2.CC_STAT_TOP])
            width = int(stats[component_index, cv2.CC_STAT_WIDTH])
            height = int(stats[component_index, cv2.CC_STAT_HEIGHT])
            center_u = left + width / 2.0
            center_v = top + height / 2.0
            best_result = DetectionResult(
                center=(float(center_u), float(center_v)),
                depth_m=target_depth,
                height_m=target_height,
                confidence=float(confidence),
                bbox=(
                    left,
                    top,
                    width,
                    height,
                ),
                elevated_mask=selected_mask,
            )
            best_rank = rank

        return best_result

    def _fit_ground_plane(
        self,
        depth_m: np.ndarray,
        valid_depth: np.ndarray,
    ) -> Optional[np.ndarray]:
        image_height, image_width = depth_m.shape
        valid_count = int(np.count_nonzero(valid_depth))
        full_x, full_y = self._normalized_coordinates(
            image_height,
            image_width,
        )
        sample_stride = max(
            1,
            int(np.sqrt(max(valid_count / 6000.0, 1.0))),
        )
        sampled_valid = valid_depth[
            0:image_height:sample_stride,
            0:image_width:sample_stride,
        ]
        sample_depth = depth_m[
            0:image_height:sample_stride,
            0:image_width:sample_stride,
        ][sampled_valid]
        sample_x = full_x[
            0:image_height:sample_stride,
            0:image_width:sample_stride,
        ][sampled_valid]
        sample_y = full_y[
            0:image_height:sample_stride,
            0:image_width:sample_stride,
        ][sampled_valid]

        minimum_samples = self.config.min_valid_ground_pixels
        if sample_depth.size < minimum_samples:
            return None

        design = np.column_stack(
            (
                sample_x,
                sample_y,
                np.ones_like(sample_x),
            )
        )
        inliers = np.ones(sample_depth.size, dtype=bool)
        coefficients = None

        for _ in range(3):
            if np.count_nonzero(inliers) < minimum_samples:
                return None
            coefficients, _, rank, _ = np.linalg.lstsq(
                design[inliers],
                sample_depth[inliers].astype(np.float64),
                rcond=None,
            )
            if rank < 3:
                return None

            residual = sample_depth - design @ coefficients
            residual_center = float(np.median(residual))
            median_deviation = float(
                np.median(np.abs(residual - residual_center))
            )
            tolerance = max(
                0.015,
                3.0 * 1.4826 * median_deviation,
            )
            new_inliers = (
                np.abs(residual - residual_center) <= tolerance
            )
            if np.array_equal(new_inliers, inliers):
                break
            inliers = new_inliers

        if coefficients is None:
            return None

        ground_depth = (
            coefficients[0] * full_x
            + coefficients[1] * full_y
            + coefficients[2]
        )
        return ground_depth.astype(np.float32)

    def _normalized_coordinates(
        self,
        image_height: int,
        image_width: int,
    ) -> Tuple[np.ndarray, np.ndarray]:
        shape = (image_height, image_width)
        cached = self._coordinate_cache.get(shape)
        if cached is not None:
            return cached

        rows, columns = np.mgrid[0:image_height, 0:image_width]
        normalized_x = (
            columns.astype(np.float32)
            - (image_width - 1) / 2.0
        ) / max(float(image_width), 1.0)
        normalized_y = (
            rows.astype(np.float32)
            - (image_height - 1) / 2.0
        ) / max(float(image_height), 1.0)
        coordinates = (normalized_x, normalized_y)
        self._coordinate_cache.clear()
        self._coordinate_cache[shape] = coordinates
        return coordinates
