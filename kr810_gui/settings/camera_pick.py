"""Camera-centred pick (phase 1 "Tới vị trí gắp (camera)") settings.

Disabled unless ``KR810_CAMERA_PICK=1``. The calibration is runtime data
(``~/.config/kr810_control/camera_pick.json``), never written by the app.
Gate values are source constants (see docs/superpowers/specs/2026-12-08-camera-pick-design.md).
"""

import os
from pathlib import Path

_REPO = Path(__file__).resolve().parents[2]
_WEBSERVER = _REPO.parent / "webserver"

CAMERA_PICK_ENABLED = os.getenv("KR810_CAMERA_PICK", "0").strip().lower() in {"1", "true", "yes", "on"}
CAMERA_PICK_CALIBRATION_PATH = Path(
    os.getenv("KR810_CAMERA_PICK_CALIBRATION",
              str(Path.home() / ".config" / "kr810_control" / "camera_pick.json"))
).expanduser()
# Empty-mold calibration (IMPORT); next to the disc calibration unless overridden.
CAMERA_PICK_MOLD_CALIBRATION_PATH = Path(
    os.getenv("KR810_CAMERA_PICK_MOLD_CALIBRATION",
              str(CAMERA_PICK_CALIBRATION_PATH.with_name("camera_pick_mold.json")))
).expanduser()
VISION_WORKER_PYTHON = Path(
    os.getenv("KR810_VISION_PYTHON", "") or str(_WEBSERVER / ".venv" / "bin" / "python")
).expanduser()
VISION_CODE_DIR = Path(os.getenv("KR810_VISION_CODE_DIR", str(_WEBSERVER / "code"))).expanduser()

HARD_LIMIT_XY_MM = (200.0, 40.0)     # calibration limits_mm may not exceed these
POSE_TOL_MM = 0.5                    # robot at the capture / verify pose before measuring
POSE_TOL_DEG = 0.5
VERIFY_PASS_MM = 1.0
VERIFY_FAIL_MM = 10.0                # a verify residual above this means something is wrong
VERIFY_MAX_ITER = 3
FRAMES = 15
MIN_VALID_FRAMES = 10
MIN_CONF = 0.5
# A whole "disc" smaller than this fraction of the largest one in the same frame (or, for the empty-mold
# check, of the mold, when outside it) is a round machine part, not a second item. Lab 2026-12-17: a bracket
# hole at the belt edge was seen as r 15 px, conf 0.50 next to the real disc r 83 px.
SPECK_RADIUS_RATIO = 0.5
MAX_SPREAD_MM = 0.5
# Background gate (capture pose only): fixed machinery strip vs the calibration's reference photo.
# The strip's pixel shift is converted with the calibration's mm_per_px (belt-plane equivalent mm).
# Same view measured 0.0-0.6 px (0-0.25 mm) / match 0.91-0.98; moved camera/pose: 100+ px / match < 0.4.
# Until 2026-12-17 the limit was 3 px (= 1.1 mm disc / 1.2 mm mold calibration).
BACKGROUND_MAX_SHIFT_MM = 1.0
BACKGROUND_MIN_MATCH = 0.7
# Run speeds: defaults of the operator's values (spec 2026-12-09-camera-pick-speeds); (min, max, default).
SPEED_LIMITS = {"joint_deg_s": (1.0, 30.0, 20.0), "linear_mm_s": (1.0, 100.0, 40.0), "descent_mm_s": (1.0, 50.0, 20.0)}
JOINT_SPEED_DEG_S = SPEED_LIMITS["joint_deg_s"][2]      # also the wizard's MoveJoint / lift speeds (unchanged)
LINEAR_SPEED_MM_S = SPEED_LIMITS["linear_mm_s"][2]
DESCENT_SPEED_MM_S = SPEED_LIMITS["descent_mm_s"][2]
# Saved operator speeds; next to the default calibration unless KR810_CAMERA_PICK_SPEEDS is set.
CAMERA_PICK_SPEEDS_PATH = Path(
    os.getenv("KR810_CAMERA_PICK_SPEEDS",
              str(Path.home() / ".config" / "kr810_control" / "camera_pick_speeds.json"))
).expanduser()
SCALE_SPEED_MM_S = 10.0          # wizard scale measurement: moves at the capture Z
# Longest scale move per direction that keeps the disc in view and the line away from
# singularities wins (spec 2026-12-09 camera-centre target §4); 10 mm is the old fixed move.
SCALE_MOVE_CANDIDATES_MM = (40.0, 30.0, 20.0, 10.0)
NEAR_SINGULAR_SPEED_MM_S = 10.0
WORKER_HELLO_TIMEOUT_SEC = 120.0
WORKER_MEASURE_TIMEOUT_SEC = 5.0

# Calibration check (spec 2026-12-16 §5.4): never writes a calibration.
CHECK_SCALE_MOVE_MM = 20.0           # +X and +Y at the capture Z, each followed by the way back
CHECK_SCALE_PASS_MM = 1.0            # |M (measured - predicted)| per move
CHECK_REPEATS = 5                    # HOME -> capture pose, photo each time
CHECK_REPEAT_TCP_MM = 0.1            # a TCP this repeatable with a background moving > ...
CHECK_REPEAT_TCP_DEG = 0.05
CHECK_REPEAT_CAMERA_SHIFT_MM = 0.4   # ... means the camera mount moves, not the robot's stop (was 1 px)
CALIBRATION_CHECK_DIR = Path(
    os.getenv("KR810_CALIBRATION_CHECK_DIR",
              str(Path.home() / ".local" / "share" / "kr810_control" / "calibration_checks"))
).expanduser()
