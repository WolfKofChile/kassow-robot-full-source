"""Detector abstraction.

A detector turns a :class:`Frame` into a tuple of :class:`Detection`. The
pipeline only depends on this small protocol, so an Ultralytics model, an
ONNX Runtime model or a remote worker process can be swapped in without
touching the pipeline or the GUI.

In the app (ROS 2) environment only ``null`` and ``simulated`` exist.
``ultralytics`` and ``onnx`` run in the separate vision environment from
phase V2. Here they raise :class:`DetectorUnavailable` and are never imported.
"""

from typing import Protocol, Tuple

from .types import Detection, Frame


class DetectorUnavailable(RuntimeError):
    """The requested detector cannot run in this environment."""


class Detector(Protocol):
    name: str

    def load(self) -> None: ...

    def detect(self, frame: Frame) -> Tuple[Detection, ...]: ...

    def close(self) -> None: ...


class NullDetector:
    """No model: frames are shown without boxes."""

    name = "null"

    def load(self):
        pass

    def detect(self, frame):
        return ()

    def close(self):
        pass


class SimulatedDetector:
    """Returns the synthetic scene's ground truth, re-labelled as simulated.

    Lets the offline GUI exercise boxes, labels and timing without a model.
    Its output is simulation data and must never be reported as detections.
    """

    name = "simulated"

    def __init__(self, confidence=0.0):
        self.confidence = float(confidence)

    def load(self):
        pass

    def detect(self, frame):
        return tuple(
            Detection(d.label, d.confidence, d.box, d.class_id, source="simulated")
            for d in frame.ground_truth
            if d.confidence >= self.confidence
        )

    def close(self):
        pass


V2_RUNTIMES = {
    "ultralytics": "Ultralytics YOLO",
    "onnx": "ONNX Runtime",
}


def make_detector(config):
    name = config.detector
    if name == "null":
        return NullDetector()
    if name == "simulated":
        return SimulatedDetector(confidence=config.confidence)
    if name in V2_RUNTIMES:
        raise DetectorUnavailable(
            f"{V2_RUNTIMES[name]} chạy trong môi trường vision riêng (worker process) — "
            "giai đoạn V2, chưa được phê duyệt. Dùng 'null' hoặc 'simulated'."
        )
    raise ValueError(f"unknown detector: {name!r}")
