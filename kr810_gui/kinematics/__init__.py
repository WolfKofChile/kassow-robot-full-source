"""KR810 kinematics (offline, observer-only): model, DH table, Jacobian, IK.

Nothing in this package sends commands to the robot. See chain.py for units,
conventions and the limits of the nominal model.
"""

from .chain import (
    SINGULAR_CONDITION_NUMBER,
    WARN_CONDITION_NUMBER,
    KinematicChain,
    SingularityReport,
    default_model_path,
    load_chain,
    load_kr810_chain,
)
from .dh import DHRow, dh_forward, dh_matrix, standard_dh
from .ik import IKResult, pose_error, rotation_vector, solve_ik

__all__ = [
    "SINGULAR_CONDITION_NUMBER",
    "WARN_CONDITION_NUMBER",
    "KinematicChain",
    "SingularityReport",
    "default_model_path",
    "load_chain",
    "load_kr810_chain",
    "DHRow",
    "dh_forward",
    "dh_matrix",
    "standard_dh",
    "IKResult",
    "pose_error",
    "rotation_vector",
    "solve_ik",
]
