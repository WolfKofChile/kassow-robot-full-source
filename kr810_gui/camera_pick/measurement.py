"""Combine the worker's frames into one disc or empty-mold measurement (or refuse).

A frame counts only if it was captured at/after ``not_before`` (the moment
the robot was confirmed still) and shows exactly one whole disc (not cut by
the image border) with enough confidence. The pixel is the per-axis median;
the spread (mm, via the calibration) shows whether disc or robot still moved.
"""

from dataclasses import dataclass
from typing import Optional

import numpy as np

from ..settings.camera_pick import MAX_SPREAD_MM, MIN_CONF, MIN_VALID_FRAMES, SPECK_RADIUS_RATIO


class MeasurementRejected(RuntimeError):
    """The frames do not give a trustworthy disc position (message = reason)."""


@dataclass(frozen=True)
class Measurement:
    pixel: np.ndarray
    spread_mm: float
    valid: int
    total: int
    image: Optional[str]


def _fresh(frames, not_before):
    return [f for f in frames if float(f.get("captured_at", -1.0)) >= not_before]


def _radius(item, key="disc_radius_px"):
    try:
        return float(item.get(key) or 0.0)
    except (TypeError, ValueError):
        return 0.0


def _without_specks(picks):
    """Whole discs minus those far smaller than the largest one in the frame (round machine parts).

    A detection without a radius is always kept; a second disc of similar size still counts.
    """
    largest = max((_radius(p) for p in picks), default=0.0)
    return [p for p in picks if not 0.0 < _radius(p) < SPECK_RADIUS_RATIO * largest]


def _metal_in_mold(picks, molds):
    """Picks that may be metal in a mold: all except small ones lying outside every whole mold."""
    largest = max((_radius(m, "cup_radius_px") for m in molds), default=0.0)

    def outside(p):
        return all(np.hypot(float(p["x"]) - float(m["x"]), float(p["y"]) - float(m["y"]))
                   > _radius(m, "cup_radius_px") for m in molds)

    return [p for p in picks
            if not (largest > 0.0 and 0.0 < _radius(p) < SPECK_RADIUS_RATIO * largest and outside(p))]


def _combine(points, total, image, cal, part, why_extra=""):
    if len(points) < MIN_VALID_FRAMES:
        raise MeasurementRejected(f"only {len(points)}/{total} fresh frames show exactly one whole {part} "
                                  f"(need {MIN_VALID_FRAMES}){why_extra}")
    px = np.asarray(points, dtype=float)
    median = np.median(px, axis=0)
    spread = float(np.max(np.linalg.norm((cal.mm_per_px @ (px - median).T).T, axis=1)))
    if spread > MAX_SPREAD_MM:
        raise MeasurementRejected(f"{part} position spread {spread:.2f} mm > {MAX_SPREAD_MM} mm "
                                  f"({part} or robot still moving)")
    return Measurement(pixel=median, spread_mm=spread, valid=len(points), total=total, image=image)


def summarize(frames, cal, *, not_before: float) -> Measurement:
    fresh = _fresh(frames, not_before)
    points, image, partial_seen = [], None, False
    for f in fresh:
        picks = f.get("picks") or []
        partial_seen |= any(p.get("partial") for p in picks)
        whole_any = _without_specks([p for p in picks if not p.get("partial")])
        whole = [p for p in whole_any if float(p.get("conf", 0.0)) >= MIN_CONF]
        if len(whole_any) == 1 and len(whole) == 1:
            points.append((float(whole[0]["x"]), float(whole[0]["y"])))
            image = f.get("image") or image
    seen = any(_without_specks([p for p in f.get("picks") or [] if not p.get("partial")]) for f in fresh)
    if fresh and not partial_seen and not seen:
        raise MeasurementRejected(f"không thấy vật trong khung (0/{len(fresh)} khung) — khuôn trống?")
    why = "; the disc is cut by the image border (partial)" if partial_seen and not points else ""
    return _combine(points, len(fresh), image, cal, "disc", why)


def summarize_mold(frames, cal, *, not_before: float) -> Measurement:
    """Centre of the one empty mold in view. Refused when any frame shows metal in it.

    Only the mold mouth itself counts (``source`` "cup_circle"): a wooden tray whose
    mold is not visible is never used instead, and makes the frame invalid.
    Like the disc, a detection cut by the image border is ignored: it can never be the
    mold the robot goes to (at the lab capture pose the model sees a white cable loop
    at the bottom edge as a partial mold, conf ~0.8).
    """
    fresh = _fresh(frames, not_before)
    points, image, cut, trays, several = [], None, False, False, False
    for f in fresh:
        if "places" not in f:
            raise MeasurementRejected("the vision worker does not report molds (restart it)")
        places, picks = f["places"] or [], f.get("picks") or []
        whole = [p for p in places if not p.get("partial")]
        if _metal_in_mold(picks, whole) or any(p.get("occupied") for p in whole):
            raise MeasurementRejected("the mold is not empty (metal seen): remove the item")
        cut |= len(whole) < len(places)
        trays |= any(p.get("source") != "cup_circle" for p in whole)
        several |= len(whole) > 1
        if len(whole) != 1:
            continue
        p = whole[0]
        if p.get("source") == "cup_circle" and float(p.get("conf", 0.0)) >= MIN_CONF:
            points.append((float(p["x"]), float(p["y"])))
            image = f.get("image") or image
    why = ""
    if several:
        why = "; more than one mold or tray in view"
    elif trays:
        why = "; a tray is in view but its mold mouth is not visible"
    elif cut:
        why = "; the mold is cut by the image border (partial)"
    return _combine(points, len(fresh), image, cal, "mold", why)


@dataclass(frozen=True)
class PairMeasurement:
    """One-pass calibration (spec 2026-12-16 §5.2): the disc and the mold it sits in, on the same frames."""

    pixel: np.ndarray          # disc
    mold: np.ndarray
    spread_mm: float
    mold_spread_mm: float
    valid: int
    total: int
    image: Optional[str]


def summarize_pair(frames, cal, *, not_before: float) -> PairMeasurement:
    """Frames with exactly one whole disc AND exactly one whole mold mouth (occupied allowed)."""
    fresh = _fresh(frames, not_before)
    discs, molds, image = [], [], None
    for f in fresh:
        if "places" not in f:
            raise MeasurementRejected("the vision worker does not report molds (restart it)")
        picks = _without_specks([p for p in (f.get("picks") or []) if not p.get("partial")])
        places = [p for p in (f.get("places") or []) if not p.get("partial")]
        if len(picks) != 1 or len(places) != 1:
            continue
        d, m = picks[0], places[0]
        if (float(d.get("conf", 0.0)) < MIN_CONF or m.get("source") != "cup_circle"
                or float(m.get("conf", 0.0)) < MIN_CONF):
            continue
        discs.append((float(d["x"]), float(d["y"])))
        molds.append((float(m["x"]), float(m["y"])))
        image = f.get("image") or image
    if len(discs) < MIN_VALID_FRAMES:
        raise MeasurementRejected(f"only {len(discs)}/{len(fresh)} fresh frames show exactly one whole disc and "
                                  f"one whole mold (need {MIN_VALID_FRAMES}): put the item in the mold, one mold "
                                  "in view")
    disc = _combine(discs, len(fresh), image, cal, "disc")
    mold = _combine(molds, len(fresh), image, cal, "mold")
    return PairMeasurement(pixel=disc.pixel, mold=mold.pixel, spread_mm=disc.spread_mm,
                           mold_spread_mm=mold.spread_mm, valid=len(discs), total=len(fresh), image=image)
