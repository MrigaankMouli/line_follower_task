"""Estimate the track direction and lateral offset in a downward camera image."""

from dataclasses import dataclass
from math import atan2

import cv2
import numpy as np


@dataclass(frozen=True)
class LineObservation:
    heading: float  # Radians from image up toward image left.
    lateral_offset: float  # Positive to the left, in units of half the image width.


def detect_line(frame: np.ndarray, black_threshold: int) -> LineObservation | None:
    """Fit the principal axis of the largest connected cluster of dark pixels."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    mask = cv2.compare(gray, black_threshold, cv2.CMP_LT)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    if count == 1:
        return None

    areas = stats[1:, cv2.CC_STAT_AREA]
    label = int(areas.argmax()) + 1
    area = stats[label, cv2.CC_STAT_AREA]
    height, width = gray.shape
    if area < max(12, 0.001 * height * width) or area >= 0.9 * height * width:
        return None

    rows, columns = np.nonzero(labels == label)
    points = np.column_stack((-rows, -columns)).astype(np.float32)
    center, axes, variances = cv2.PCACompute2(points, mean=None)
    if variances[0, 0] < 1.1 * variances[1, 0]:
        return None

    forward, left = (float(value) for value in axes[0])
    lateral_offset = (float(center[0, 1]) + (width - 1) / 2) / (width / 2)

    # The fitted axis has two signs. Follow it toward the top of the image.
    # At a nearly transverse segment, use the side where the cluster extends.
    if abs(forward) < 0.15 and abs(lateral_offset) > 0.05:
        reverse = left * lateral_offset < 0
    else:
        reverse = forward < 0 or (forward == 0 and left < 0)
    if reverse:
        forward, left = -forward, -left

    return LineObservation(atan2(left, forward), lateral_offset)
