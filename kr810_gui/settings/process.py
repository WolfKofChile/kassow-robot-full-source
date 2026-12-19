"""Operator-built processes (spec docs/superpowers/specs/2026-12-11-process-lists-design.md)."""

import os
from pathlib import Path

# processes/<name>.json, tray.json, cell_state.json and warehouse.json live here.
PROCESS_DATA_DIR = Path(
    os.getenv("KR810_PROCESS_DIR", str(Path.home() / ".config" / "kr810_control"))
).expanduser()

# Run speed presets (joint deg/s, MoveLinear mm/s, descent mm/s); the first one is the default.
SPEED_PRESETS = (
    ("Chậm", {"joint_deg_s": 10.0, "linear_mm_s": 20.0, "descent_mm_s": 10.0}),
    ("Vừa", {"joint_deg_s": 20.0, "linear_mm_s": 40.0, "descent_mm_s": 20.0}),
    ("Nhanh", {"joint_deg_s": 30.0, "linear_mm_s": 80.0, "descent_mm_s": 40.0}),
)

WAIT_STEP_SEC = (0.1, 60.0)
LIFT_STEP_MM = (10.0, 300.0)
LIFT_DEFAULT_MM = 100.0

SENSOR_WAIT_SEC = (30.0, 600.0)     # how long a run waits for the "conveyor stopped" signal
SENSOR_WAIT_DEFAULT_SEC = 180.0

# Warehouse commands (spec 2026-12-18-warehouse-cell-commands-design.md)
WAREHOUSE_STATION_LETTER_DEFAULT = "G"
WAREHOUSE_STATION_NUMBER_DEFAULT = 7
WAREHOUSE_CELL_NUMBERS = (1, 99)
WAREHOUSE_MESSAGE_GAP_SEC = 0.5     # RFID -> import: a receiver that keeps only the latest value still sees both

TRAY_LIFT_MM = 100.0                # "Lưu ô": straight up after teaching a slot
TEACH_LIFT_SPEED_MM_S = 10.0
TEST_JOINT_SPEED_DEG_S = 10.0       # point / slot test runs
TEST_LINEAR_SPEED_MM_S = 10.0

LINE_MAX_ROT_DEG = 5.0              # a straight line keeps the tool orientation (same limit as a vertical pair)

# Releasing an item into the mold
ITEM_CLEAR_MM = 100.0               # measured 2026-12-11: grip Z 95, the item is out of the mold at Z 195
DROP_CLEARANCE_MM = (0.0, 10.0)     # release Z above the Z gripped in the mold
DROP_CLEARANCE_DEFAULT_MM = 3.0
DROP_SLOW_MM = 20.0
DROP_SLOW_SPEED_MM_S = 5.0
HEIGHT_STEP_MM = 1.0

# Two grips (spec 2026-12-16 §5.3): EXPORT grips the disc in the mold, IMPORT grips it on the tray.
IMPORT_GRIP_FILE = "import_grip.json"
TAKE_OFFSET_MAX_MM = 20.0           # |Z lấy - Z đặt|
TAKE_TEACH_XY_MM = 2.0              # robot XY / orientation from the slot when the tray grip is taught
TAKE_TEACH_DEG = 2.0
IMPORT_TRIAL_ABOVE_MM = 10.0        # "Thử Nhập" stops this far above the predicted touch Z, still holding
IMPORT_STEP_BELOW_MM = 5.0          # 1 mm steps go down to predicted - 5 mm (never below GO_TO_MIN_Z_MM)
IMPORT_TOUCH_WINDOW_MM = 5.0        # saved touch Z within predicted +- 5 mm
IMPORT_RELEASE_ABOVE_MM = 10.0      # touch Z <= release Z <= touch Z + 10 mm
IMPORT_WARN_MM = 2.0                # touch further than this from the prediction: yellow warning
IMPORT_MOLD_Z_TOL_MM = 0.5          # mold calibration grip Z changed more than this: re-teach the release Z
