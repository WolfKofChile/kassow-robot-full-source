"""Camera calibration extension points (analysis and display only).

These helpers prepare a later mapping from image coordinates to the robot's
table plane, for example to report where a detected object lies relative to
stations A and B in telemetry. They are not wired to robot motion: no value
computed here may become a robot target without a separate, approved safety
design (phase V5+).
"""

from dataclasses import dataclass
from typing import Sequence, Tuple

import numpy as np


@dataclass(frozen=True)
class CameraIntrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int
    distortion: Tuple[float, ...] = ()  # OpenCV order k1, k2, p1, p2, k3 (unused until V4)

    def __post_init__(self):
        if self.fx <= 0 or self.fy <= 0 or self.width <= 0 or self.height <= 0:
            raise ValueError("focal lengths and image size must be > 0")

    def normalized_to_pixel(self, x, y):
        return (float(x) * self.width, float(y) * self.height)

    def pixel_to_normalized(self, u, v):
        return (float(u) / self.width, float(v) / self.height)

    def pixel_to_ray(self, u, v):
        """Undistortion-free pinhole ray (x/z, y/z) in the camera frame."""
        return ((float(u) - self.cx) / self.fx, (float(v) - self.cy) / self.fy)


class PlanarHomography:
    """3×3 mapping from image pixels to a plane (e.g. the table, in mm)."""

    def __init__(self, matrix):
        matrix = np.asarray(matrix, dtype=float)
        if matrix.shape != (3, 3) or abs(np.linalg.det(matrix)) < 1e-12:
            raise ValueError("homography must be a non-singular 3x3 matrix")
        self.matrix = matrix / matrix[2, 2] if abs(matrix[2, 2]) > 1e-12 else matrix

    def image_to_plane(self, u, v):
        x, y, w = self.matrix @ np.array([float(u), float(v), 1.0])
        if abs(w) < 1e-12:
            raise ValueError("point maps to infinity")
        return (float(x / w), float(y / w))

    @classmethod
    def from_correspondences(cls, image_points: Sequence[Tuple[float, float]],
                             plane_points: Sequence[Tuple[float, float]]):
        """Direct linear transform from ≥ 4 non-collinear point pairs."""
        if len(image_points) != len(plane_points) or len(image_points) < 4:
            raise ValueError("need at least 4 matching image/plane points")
        rows = []
        for (u, v), (x, y) in zip(image_points, plane_points):
            rows.append([-u, -v, -1.0, 0.0, 0.0, 0.0, u * x, v * x, x])
            rows.append([0.0, 0.0, 0.0, -u, -v, -1.0, u * y, v * y, y])
        _, singular, vt = np.linalg.svd(np.asarray(rows, dtype=float))
        if singular[-2] < 1e-9:
            raise ValueError("points are degenerate (collinear or repeated)")
        return cls(vt[-1].reshape(3, 3))
