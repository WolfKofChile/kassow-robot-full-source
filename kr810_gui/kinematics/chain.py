"""KR810 serial kinematic chain read from the robot description (URDF).

Units are metres and radians. Joint angles follow the model's convention
(zero = the model's zero pose); whether the controller reports the same zero
and sign is not verified yet. The flange frame is the model's
``kassow_end_effector`` link; no tool (quick changer, gripper) is included.

Observer only: nothing in this package commands the robot.
"""

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np

# Jacobian condition-number thresholds. Reference: MoveIt Servo (Humble)
# defaults - lower_singularity_threshold 17 (start slowing down) and
# hard_stop_singularity_threshold 30 (halt). The condition number of the
# full 6xN Jacobian in SI units (m, rad) is unit-dependent; these values are
# a documented starting point, not a measured property of the KR810.
WARN_CONDITION_NUMBER = 17.0
SINGULAR_CONDITION_NUMBER = 30.0

BASE_LINK = "kassow_base"
TIP_LINK = "kassow_end_effector"


def default_model_path():
    """The checked-in robot description used by the application."""
    return Path(__file__).resolve().parents[2] / "models" / "kr810" / "kr810_portable.urdf"


def _vector(text, default):
    if not text:
        return np.array(default, dtype=float)
    values = [float(v) for v in text.split()]
    if len(values) != 3:
        raise ValueError(f"expected three values, got {text!r}")
    return np.array(values, dtype=float)


def _rpy_rotation(rpy):
    roll, pitch, yaw = rpy
    cr, sr, cp, sp, cy, sy = (
        math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    )
    # URDF convention: R = Rz(yaw) * Ry(pitch) * Rx(roll)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def _origin_matrix(element):
    T = np.eye(4)
    if element is not None:
        T[:3, :3] = _rpy_rotation(_vector(element.attrib.get("rpy"), [0.0, 0.0, 0.0]))
        T[:3, 3] = _vector(element.attrib.get("xyz"), [0.0, 0.0, 0.0])
    return T


def _axis_rotation(axis, angle):
    x, y, z = axis
    K = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    T = np.eye(4)
    T[:3, :3] = np.eye(3) + math.sin(angle) * K + (1.0 - math.cos(angle)) * (K @ K)
    return T


@dataclass(frozen=True)
class SingularityReport:
    """Conditioning of the 6xN geometric Jacobian at one configuration."""

    min_singular_value: float
    condition_number: float
    manipulability: float  # Yoshikawa measure: product of singular values

    @property
    def near_singular(self):
        return self.condition_number >= WARN_CONDITION_NUMBER

    @property
    def is_singular(self):
        return self.condition_number >= SINGULAR_CONDITION_NUMBER


@dataclass(frozen=True)
class _Step:
    name: str
    origin: np.ndarray
    axis: object  # unit vector for revolute joints, None for fixed
    lower: float
    upper: float


class KinematicChain:
    """Serial chain from the base link to the flange."""

    def __init__(self, steps):
        self._steps = tuple(steps)
        revolute = [s for s in self._steps if s.axis is not None]
        self.joint_names = tuple(s.name for s in revolute)
        self.dof = len(revolute)
        self.lower_limits = np.array([s.lower for s in revolute], dtype=float)
        self.upper_limits = np.array([s.upper for s in revolute], dtype=float)

    def _joints(self, q):
        q = np.asarray(q, dtype=float).reshape(-1)
        if q.shape != (self.dof,):
            raise ValueError(f"expected {self.dof} joint values, got {q.shape[0]}")
        if not np.all(np.isfinite(q)):
            raise ValueError("joint values must be finite")
        return q

    def frames(self, q):
        """``(flange_pose, [(axis_point, axis_unit_vector), ...])`` in the base frame."""
        q = self._joints(q)
        T = np.eye(4)
        axes = []
        index = 0
        for step in self._steps:
            T = T @ step.origin
            if step.axis is not None:
                axes.append((T[:3, 3].copy(), T[:3, :3] @ step.axis))
                T = T @ _axis_rotation(step.axis, q[index])
                index += 1
        return T, axes

    def forward(self, q):
        """4x4 flange pose in the base frame (metres)."""
        return self.frames(q)[0]

    def jacobian(self, q):
        """6xN geometric Jacobian of the flange: rows 0-2 linear, 3-5 angular."""
        T, axes = self.frames(q)
        tip = T[:3, 3]
        J = np.zeros((6, self.dof))
        for i, (point, axis) in enumerate(axes):
            J[:3, i] = np.cross(axis, tip - point)
            J[3:, i] = axis
        return J

    def singularity(self, q):
        s = np.linalg.svd(self.jacobian(q), compute_uv=False)
        smallest = float(s[-1])
        condition = float(s[0] / smallest) if smallest > 0.0 else math.inf
        return SingularityReport(smallest, condition, float(np.prod(s)))

    def within_limits(self, q, tolerance=1e-12):
        q = self._joints(q)
        return bool(np.all(q >= self.lower_limits - tolerance) and np.all(q <= self.upper_limits + tolerance))


def load_chain(path, base_link=BASE_LINK, tip_link=TIP_LINK):
    """Read the serial chain ``base_link`` -> ``tip_link`` from a URDF file."""
    root = ET.parse(str(path)).getroot()
    by_child = {}
    for joint in root.findall("joint"):
        child = joint.find("child")
        if child is not None:
            by_child[child.attrib["link"]] = joint
    steps = []
    link = tip_link
    while link != base_link:
        joint = by_child.get(link)
        if joint is None:
            raise ValueError(f"no joint chain from {base_link!r} to {tip_link!r} (stopped at {link!r})")
        kind = joint.attrib.get("type")
        name = joint.attrib.get("name", "")
        origin = _origin_matrix(joint.find("origin"))
        if kind == "fixed":
            steps.append(_Step(name, origin, None, 0.0, 0.0))
        elif kind in ("revolute", "continuous"):
            axis = _vector(joint.find("axis").attrib.get("xyz") if joint.find("axis") is not None else None,
                           [1.0, 0.0, 0.0])
            axis = axis / np.linalg.norm(axis)
            limit = joint.find("limit")
            if kind == "revolute" and limit is not None:
                lower, upper = float(limit.attrib.get("lower", 0.0)), float(limit.attrib.get("upper", 0.0))
            else:
                lower, upper = -math.inf, math.inf
            steps.append(_Step(name, origin, axis, lower, upper))
        else:
            raise ValueError(f"unsupported joint type {kind!r} for {name!r}")
        link = joint.find("parent").attrib["link"]
    return KinematicChain(reversed(steps))


def load_kr810_chain(path=None):
    """The KR810 chain from the checked-in description (or ``path``)."""
    return load_chain(path or default_model_path())
