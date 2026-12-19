"""Damped-least-squares inverse kinematics for the redundant KR810 (7 joints).

Method: iterative DLS (Wampler; Nakamura & Hanafusa) with damping that rises
only near a singularity (smallest singular value below a threshold), so the
joint step stays bounded there and accuracy is unaffected elsewhere. The
seventh degree of freedom is resolved by a null-space term that keeps the
solution close to the seed configuration. Joint limits are enforced on every
iteration.

Observer only: this computes joint values; it never sends a motion command.
"""

import math
from dataclasses import dataclass

import numpy as np

from .chain import SingularityReport


@dataclass(frozen=True)
class IKResult:
    q: np.ndarray
    converged: bool
    iterations: int
    position_error_m: float
    orientation_error_rad: float
    within_limits: bool
    singularity: SingularityReport


def rotation_vector(R):
    """Axis-angle vector of a rotation matrix (robust near 0 and pi)."""
    cosine = max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))
    angle = math.acos(cosine)
    skew = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if angle < 1e-9:
        return 0.5 * skew
    if math.pi - angle < 1e-6:
        axis = np.sqrt(np.maximum((np.diag(R) + 1.0) / 2.0, 0.0))
        k = int(np.argmax(axis))
        axis[[i for i in range(3) if i != k]] *= np.sign(R[k, [i for i in range(3) if i != k]])
        return angle * axis / np.linalg.norm(axis)
    return angle / (2.0 * math.sin(angle)) * skew


def pose_error(current, target):
    """6-vector [position error (m); orientation error (rad)] in the base frame."""
    error = np.zeros(6)
    error[:3] = target[:3, 3] - current[:3, 3]
    error[3:] = rotation_vector(target[:3, :3] @ current[:3, :3].T)
    return error


def solve_ik(
    chain,
    target,
    seed,
    *,
    max_iterations=200,
    position_tolerance_m=5e-5,
    orientation_tolerance_rad=math.radians(0.05),
    max_step_rad=math.radians(5.0),
    damping_max=0.1,
    singular_value_threshold=0.05,
    nullspace_gain=0.1,
):
    """Joint values reaching ``target`` (4x4 flange pose) starting from ``seed``.

    Never raises for unreachable targets: ``converged`` is False and ``q`` is
    the last finite, limit-respecting iterate.
    """
    target = np.asarray(target, dtype=float)
    if target.shape != (4, 4):
        raise ValueError("target must be a 4x4 pose")
    lower, upper = chain.lower_limits, chain.upper_limits
    seed = np.clip(np.asarray(seed, dtype=float).reshape(-1), lower, upper)
    q = seed.copy()
    identity = np.eye(chain.dof)
    converged = False
    iterations = 0
    for iterations in range(1, max_iterations + 1):
        error = pose_error(chain.forward(q), target)
        if np.linalg.norm(error[:3]) <= position_tolerance_m and np.linalg.norm(error[3:]) <= orientation_tolerance_rad:
            converged = True
            iterations -= 1
            break
        J = chain.jacobian(q)
        U, s, Vt = np.linalg.svd(J, full_matrices=False)
        smallest = s[-1]
        if smallest >= singular_value_threshold:
            damping_sq = 0.0
        else:
            damping_sq = (1.0 - (smallest / singular_value_threshold) ** 2) * damping_max ** 2
        J_dls = Vt.T @ np.diag(s / (s ** 2 + damping_sq)) @ U.T
        step = J_dls @ error
        step += (identity - J_dls @ J) @ (nullspace_gain * (seed - q))
        largest = np.abs(step).max()
        if largest > max_step_rad:
            step *= max_step_rad / largest
        q = np.clip(q + step, lower, upper)
    final = pose_error(chain.forward(q), target)
    return IKResult(
        q=q,
        converged=converged,
        iterations=iterations,
        position_error_m=float(np.linalg.norm(final[:3])),
        orientation_error_rad=float(np.linalg.norm(final[3:])),
        within_limits=chain.within_limits(q),
        singularity=chain.singularity(q),
    )
