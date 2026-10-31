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
