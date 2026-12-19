"""Standard Denavit-Hartenberg parameters derived from the kinematic chain.

Convention: A_i = Rz(theta_i) * Tz(d_i) * Tx(a_i) * Rx(alpha_i), with
theta_i = q_i + theta_offset_i. Frame 0 is the base frame (z0 along joint 1);
frame N is placed at the flange with z along the last joint axis. The values
are the nominal model geometry, not a calibration of the physical robot.
"""

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class DHRow:
    index: int
    theta_offset: float  # rad
    d: float  # m
    a: float  # m
    alpha: float  # rad

    @property
    def theta_offset_deg(self):
        return math.degrees(self.theta_offset)

    @property
    def d_mm(self):
        return self.d * 1000.0

    @property
    def a_mm(self):
        return self.a * 1000.0

    @property
    def alpha_deg(self):
        return math.degrees(self.alpha)


def dh_matrix(theta, d, a, alpha):
    ct, st, ca, sa = math.cos(theta), math.sin(theta), math.cos(alpha), math.sin(alpha)
    return np.array([
        [ct, -st * ca, st * sa, a * ct],
        [st, ct * ca, -ct * sa, a * st],
        [0.0, sa, ca, d],
        [0.0, 0.0, 0.0, 1.0],
    ])


def _clean(value, eps=1e-12):
    return 0.0 if abs(value) < eps else float(value)


def standard_dh(chain):
    """``(rows, tool)``: DH rows and the constant flange pose in DH frame N."""
    flange, axes = chain.frames(np.zeros(chain.dof))
    lines = [(point, axis / np.linalg.norm(axis)) for point, axis in axes]
    n = len(lines)
    o_prev, z_prev, x_prev = np.zeros(3), lines[0][1], np.array([1.0, 0.0, 0.0])
    rows = []
    for i in range(n):
        p2, z = (lines[i + 1] if i < n - 1 else (flange[:3, 3], lines[n - 1][1]))
        cross = np.cross(z_prev, z)
        if np.linalg.norm(cross) > 1e-9:  # skew or intersecting axes: common normal
            w0 = o_prev - p2
            a_, b_, c_ = z_prev @ z_prev, z_prev @ z, z @ z
            d_, e_ = z_prev @ w0, z @ w0
            den = a_ * c_ - b_ * b_
            s, t = (b_ * e_ - c_ * d_) / den, (a_ * e_ - b_ * d_) / den
            foot, origin = o_prev + s * z_prev, p2 + t * z
            normal = origin - foot
            x = normal / np.linalg.norm(normal) if np.linalg.norm(normal) > 1e-9 else cross / np.linalg.norm(cross)
        else:  # parallel or collinear axes
            w = p2 - o_prev
            normal = w - (w @ z_prev) * z_prev
            if np.linalg.norm(normal) > 1e-9:
                foot = o_prev + (w @ z_prev) * z_prev if i == n - 1 else o_prev
                origin, x = foot + normal, normal / np.linalg.norm(normal)
            else:
                foot = o_prev + (w @ z_prev) * z_prev
                origin, x = foot, x_prev
        rows.append(DHRow(
            index=i + 1,
            theta_offset=_clean(math.atan2(np.cross(x_prev, x) @ z_prev, x_prev @ x)),
            d=_clean((foot - o_prev) @ z_prev),
            a=_clean((origin - foot) @ x),
            alpha=_clean(math.atan2(np.cross(z_prev, z) @ x, z_prev @ z)),
        ))
        o_prev, z_prev, x_prev = origin, z, x
    T_n = np.eye(4)
    for row in rows:
        T_n = T_n @ dh_matrix(row.theta_offset, row.d, row.a, row.alpha)
    tool = np.linalg.inv(T_n) @ flange
    tool[np.abs(tool) < 1e-12] = 0.0
    return tuple(rows), tool


def dh_forward(rows, q, tool=None):
    """Flange pose from DH rows (joint values in radians)."""
    T = np.eye(4)
    for qi, row in zip(np.asarray(q, dtype=float), rows):
        T = T @ dh_matrix(qi + row.theta_offset, row.d, row.a, row.alpha)
    return T @ tool if tool is not None else T
