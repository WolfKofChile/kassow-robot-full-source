"""Fit the pixel-per-mm matrix from small robot moves with the disc standing still.

Model: pixel = p0 + A @ move (move = robot BASE XY offset from the capture pose,
mm). The reference shot (move 0) is included, p0 is fitted with A so one
noisy shot does not bias the matrix.
"""

from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np

SCALE_RANGE_MM_PER_PX = (0.2, 0.6)
AXES_ANGLE_RANGE_DEG = (80.0, 100.0)
MAX_RESIDUAL_PX = 1.5  # long moves cross more of the lens (spec 2026-12-09 camera-centre target §4)


@dataclass(frozen=True)
class ScaleFit:
    px_per_mm: np.ndarray
    mm_per_px: np.ndarray
    residual_px: float
    scales_mm_per_px: Tuple[float, float]
    axes_angle_deg: float


def fit_px_per_mm(moves_mm, pixels, ref_pixel) -> ScaleFit:
    moves = np.vstack([[0.0, 0.0], np.asarray(moves_mm, float)])
    pix = np.vstack([np.asarray(ref_pixel, float), np.asarray(pixels, float)])
    design = np.hstack([np.ones((len(moves), 1)), moves])          # [1, dx, dy]
    coef, *_ = np.linalg.lstsq(design, pix, rcond=None)              # rows: p0, A[:,0], A[:,1]
    A = coef[1:].T
    residual = float(np.max(np.linalg.norm(design @ coef - pix, axis=1)))
    cols = np.linalg.norm(A, axis=0)
    cos = float(A[:, 0] @ A[:, 1] / (cols[0] * cols[1]))
    return ScaleFit(px_per_mm=A, mm_per_px=np.linalg.inv(A), residual_px=residual,
                    scales_mm_per_px=(float(1.0 / cols[0]), float(1.0 / cols[1])),
                    axes_angle_deg=float(np.degrees(np.arccos(np.clip(cos, -1.0, 1.0)))))


def check_scale(fit: ScaleFit) -> Optional[str]:
    """Reason the fit is not trustworthy, or None."""
    lo, hi = SCALE_RANGE_MM_PER_PX
    if not all(lo <= s <= hi for s in fit.scales_mm_per_px):
        return f"scale {np.round(fit.scales_mm_per_px, 3).tolist()} mm/px outside {lo}-{hi}"
    a0, a1 = AXES_ANGLE_RANGE_DEG
    if not a0 <= fit.axes_angle_deg <= a1:
        return f"angle between robot X/Y axes in the image is {fit.axes_angle_deg:.1f} deg (expected {a0:g}-{a1:g})"
    if fit.residual_px > MAX_RESIDUAL_PX:
        return f"fit residual {fit.residual_px:.2f} px > {MAX_RESIDUAL_PX:g} px (disc or robot moved?)"
    return None
