import math
import os


def _vector_env(name, size):
    """``"x,y,z"`` from the environment, or None when unset/invalid."""
    raw = os.getenv(name, "").strip()
    if not raw:
        return None
    try:
        values = tuple(float(v) for v in raw.replace(";", ",").split(","))
    except ValueError:
        return None
    if len(values) != size or not all(math.isfinite(v) for v in values):
        return None
    return values


# MoveJoint uses TT_VEL in deg/s. These values are not requested durations.
DEFAULT_MOTION_RATE = 10
MIN_MOVE_TIME_SEC = 0.5
MAX_MOVE_TIME_SEC = 30.0
MAX_REQUESTED_JOINT_SPEED_DEG_S = 30.0
MOTION_RESPONSE_TIMEOUT_SEC = 5.0
MOTION_RESPONSE_MARGIN_SEC = 10.0
MOVE_SERVICE_HARD_TIMEOUT_SEC = 600.0
MOVE_POST_ARRIVAL_RESPONSE_GRACE_SEC = 30.0
MOTION_ARRIVAL_TIMEOUT_SEC = 600.0
MOTION_TOLERANCE_DEG = 0.25
MOTION_STABLE_SAMPLES = 5
STATE_STALE_SEC = 5.0

# MoveLinear uses TT_VEL in mm/s.
DEFAULT_CARTESIAN_STEP_MM = 5.0
DEFAULT_CARTESIAN_SPEED_MM_S = 20.0
MAX_CARTESIAN_STEP_MM = 50.0
CARTESIAN_POSITION_TOLERANCE_MM = 0.75
CARTESIAN_ORIENTATION_TOLERANCE_DEG = 1.0
CARTESIAN_STABLE_SAMPLES = 3
CARTESIAN_ARRIVAL_MARGIN_SEC = 6.0
PHASE1_LINEAR_NO_PROGRESS_TIMEOUT_SEC = 30.0
PHASE1_LINEAR_PROGRESS_POS_EPS_MM = 0.25
PHASE1_LINEAR_PROGRESS_ROT_EPS_DEG = 0.25
DEFAULT_PHASE1_CARTESIAN_SPEED_MM_S = 20.0
MAX_PHASE1_CARTESIAN_SPEED_MM_S = 100.0

# Safety-critical known working baseline. Do not change without explicit approval.
HOME_JOINTS_DEG = [0, 0, 0, 90, 0.0, 90, 0]

# Roadmap phase 1 safety gates (added 2026-10-31; pending physical validation).
# Direct KORD sample age that still counts as live for arrival confirmation.
# Same window in which KORD has priority over /joint_states in the fusion.
KORD_ARRIVAL_MAX_AGE_SEC = 0.35
# Continuous KORD loss after the MoveJoint service answered -> fail the move.
KORD_LOSS_TIMEOUT_SEC = 2.0
# Jog dead-man: jog stops when the GUI keep-alive is older than this.
JOG_DEADMAN_SEC = 0.3
JOG_KEEPALIVE_MS = 100
# Automated cycles start only near HOME or the source approach pose (max |dq|).
START_POSE_TOLERANCE_DEG = 3.0


# ---------------------------------------------------------------------------
# XYZ motion improvements (S3-S5). Pending physical validation at low Master
# Speed; see docs/EXPERIMENT_PLAN.md before any operator test.
# ---------------------------------------------------------------------------
# S3: MoveLinear XYZ step pre-send checks.
XYZ_POSE_MAX_AGE_SEC = 0.5  # the controller TCP the target is built from
XYZ_SETTLE_TIMEOUT_SEC = 2.0  # robot must be still before a step is computed
XYZ_HOLD_POSITION_MM = 2.0  # reuse the last commanded orientation while the
XYZ_HOLD_ROTATION_DEG = 1.0  # robot is still where the last step put it
XYZ_NEAR_SINGULAR_SPEED_MM_S = 10.0  # speed cap when condition >= 17

# S4: optional joint-space XYZ step (IK -> MoveJoint). Unavailable until the
# tool offset measured by a *passing* S2 validation is configured, e.g.
#   KR810_TOOL_OFFSET_MM="0,0,182.5"   (flange frame, mm)
TOOL_OFFSET_MM = _vector_env("KR810_TOOL_OFFSET_MM", 3)
JOINT_STEP_MODEL_TOLERANCE_MM = 1.0  # model TCP vs controller TCP before a step
JOINT_STEP_MAX_JOINT_CHANGE_DEG = 10.0
JOINT_STEP_LIMIT_MARGIN_DEG = 2.0
JOINT_STEP_MAX_DEVIATION_MM = 1.0  # joint path vs straight line
JOINT_STEP_MAX_ROTATION_DEVIATION_DEG = 0.5
JOINT_STEP_MAX_SPEED_DEG_S = 10.0
JOINT_STEP_ARRIVAL_CHECK_MM = 2.0  # reported TCP vs intended target after arrival

# S5: press-and-hold Cartesian jog (Kassow jog_linear in the BASE frame).
DEFAULT_LINEAR_JOG_SPEED_MM_S = 20.0
MAX_LINEAR_JOG_SPEED_MM_S = 50.0
JOG_FRAME_SELECT_TIMEOUT_SEC = 1.0  # BASE must be confirmed before any velocity

# Manual "Đi tới" J1-J7 / XYZ (spec 2026-12-11-manual-go-to). Refused, never clamped.
GO_TO_JOINT_LIMITS_DEG = ((-360.0, 360.0), (-70.0, 180.0), (-360.0, 360.0), (-70.0, 180.0),
                          (-360.0, 360.0), (-360.0, 360.0), (-360.0, 360.0))  # = the KR810 model limits
GO_TO_JOINT_SPEED_DEG_S = (1.0, MAX_REQUESTED_JOINT_SPEED_DEG_S)
GO_TO_XYZ_SPEED_MM_S = (1.0, 50.0)
GO_TO_MAX_AXIS_MM = 300.0  # per axis, from the pose at the press
GO_TO_MIN_Z_MM = 90.0  # lowest target Z (controller TCP)
GO_TO_MIN_CHANGE_MM = 0.05
GO_TO_START_TOL_MM = 1.0  # robot moved more than this since the press: refuse
GO_TO_START_TOL_DEG = 0.5
GO_TO_PATH_SAMPLES = 600  # path check: 1 mm samples even on the longest line
