# Camera Pick Phase 1 ("Tới vị trí gắp (camera)") Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** One operator command makes the KR810 go to the capture pose, measure the disc with the off-axis C920, verify the correction, and stop concentric above/at the pick point (gripper not closed).

**Architecture:** Pure-NumPy math and gates in `kr810_gui/camera_pick/`; a vision worker subprocess (vision venv) owns the camera and model and returns pixels over JSON lines; `CameraPickTask` sequences motion through the existing `RecordingMotion` API; `RobotApplication.camera_pick_to_grip()` adds claim/epoch/feature-flag gates; a Qt tab shows status, preview and steps.

**Tech Stack:** Python 3.10 (ROS 2 Humble env: NumPy 1.21, OpenCV 4.5.4, PySide6), vision venv `webserver/.venv` (torch, ultralytics, OpenCV 5), `unittest`.

**Spec:** `docs/superpowers/specs/2026-12-08-camera-pick-design.md` (approved 2026-12-08).

## Global Constraints

- Feature flag `KR810_CAMERA_PICK=1` required; default **off**.
- Calibration file `KR810_CAMERA_PICK_CALIBRATION`, default `~/.config/kr810_control/camera_pick.json`; runtime data, never written by the app; re-read and validated at every run start.
- Limits default X ±120 mm, Y ±25 mm (from the calibration file `limits_mm`), hard caps X 200 mm, Y 40 mm.
- Capture-pose gate: TCP ≤ 0.5 mm and RPY ≤ 0.5° (wrapped) from the calibration capture pose (or the current verify pose).
- Measurement: 15 frames captured after the settle time; ≥ 10 frames with exactly one whole disc (`partial` false) and `conf ≥ 0.5`; median pixel; spread ≤ 0.5 mm.
- Verify loop: ≤ 3 iterations, pass at residual ≤ 1.0 mm, error if a residual > 10 mm.
- Speeds: MoveJoint 20 deg/s, horizontal/diagonal MoveLinear 40 mm/s, final descent 20 mm/s.
- Tool orientation for every MoveLinear = RPY measured at the capture pose after the MoveJoint.
- Any failed gate stops where the robot is (no automatic retreat); gripper is never actuated by this feature.
- Worker timeouts: `hello` 120 s, `measure` 5 s; a timeout kills the worker.
- Camera found by name (`C920`), never by `/dev/video` index.
- Vision code never imports robot/application/ROS/MQTT; only `tasks/camera_pick.py` and `application/core.py` import `kr810_gui.camera_pick`.
- User rules for this repository session: no git commits unless the user asks; never run the full test suite (run the listed test modules only); never touch `~/.config/kr810_control/phase1_points.json`; tests use temporary paths and fakes only, never the robot, camera or broker.

## Review Focus

1. Operator presses the button with the robot far from HOME and the capture pose → the long MoveJoint must be refused unless current joints are within 3° (`START_POSE_TOLERANCE_DEG`) of HOME or the capture pose (test in Task 6).
2. ABORT pressed while the worker is measuring (~1 s) → no motion after `measure` returns (test in Task 5).
3. Camera unplugged / C920 not found → `hello` returns an error, the button stays disabled with that reason, nothing moves (tests in Tasks 3 and 7).
4. Calibration file edited (or corrupted) between runs → re-read at start; invalid file refuses the run with the field named (test in Task 1).
5. A stale reply from a killed worker or a reply with another `id` → ignored, never used as a measurement (test in Task 3).

---

### Task 1: Calibration model, settings and import script

**Files:**
- Create: `kr810_gui/camera_pick/__init__.py`, `kr810_gui/camera_pick/calibration.py`, `kr810_gui/settings/camera_pick.py`, `scripts/import_camera_pick_calibration.py`
- Test: `tests/test_camera_pick_calibration.py`

**Interfaces:**
- Produces:
  - `CameraPickCalibration` (frozen dataclass): `reference_pixel: ndarray(2)`, `mm_per_px: ndarray(2,2)`, `px_per_mm: ndarray(2,2)`, `capture_tcp: ndarray(3)`, `capture_rpy: ndarray(3)`, `capture_joints: tuple[7]`, `pick_tcp: ndarray(3)`, `approach_z: float`, `limits_xy: tuple[float, float]`, `focus_absolute: int|None`, `created: str`
  - `load_calibration(path) -> CameraPickCalibration`; raises `CalibrationError(str)` naming the bad field.
  - `solve(cal, pixel, robot_xy) -> PickSolution` with fields `offset_mm (2)`, `residual_mm (2)`, `verify_tcp (3)`, `approach_tcp (3)`, `pick_tcp (3)`; formula `d = (R − C) + M·(ref − p)`, verify `C + d` at capture Z, approach/pick `N + d`.
  - Settings: `CAMERA_PICK_ENABLED`, `CAMERA_PICK_CALIBRATION_PATH`, `VISION_WORKER_PYTHON` (default `<repo>/../webserver/.venv/bin/python`), `VISION_CODE_DIR` (default `<repo>/../webserver/code`), `HARD_LIMIT_XY_MM = (200.0, 40.0)`, `POSE_TOL_MM = 0.5`, `POSE_TOL_DEG = 0.5`, `VERIFY_PASS_MM = 1.0`, `VERIFY_FAIL_MM = 10.0`, `VERIFY_MAX_ITER = 3`, `FRAMES = 15`, `MIN_VALID_FRAMES = 10`, `MIN_CONF = 0.5`, `MAX_SPREAD_MM = 0.5`, `JOINT_SPEED_DEG_S = 20.0`, `LINEAR_SPEED_MM_S = 40.0`, `DESCENT_SPEED_MM_S = 20.0`.

- [ ] **Step 1: Write failing tests** (fixture dict = `spike_camera_pick/calibration_v2.json` values but capture tcp `[142.0, -708.0, 390.0]`, pick `[142.0, -783.0, 95.0]`, `approach_z_mm` 195, limits 120/25, written to a temp file):
  - `test_solve_reproduces_robot_test_2059`: pixel (749.5, 321.9), robot at capture → offset ≈ (−55.1, −13.8) ±0.05, verify (86.9, −721.8, 390), pick (86.9, −796.8, 95).
  - `test_solve_verify_iteration_2112`: pixel (609.0, 354.2), robot (86.9, −721.8) → |residual| ≈ 2.75 ±0.05, offset ≈ (−56.1, −16.4).
  - `test_solve_verify_pass_2114`: pixel (605.9, 361.2), robot (85.9, −724.4) → |residual| ≤ 0.3, pick ≈ (86.1, −799.4).
  - `test_rejects_bad_files`: missing `reference_pixel`, singular `mm_per_px`, scale outside 0.2–0.6 mm/px, `joints_deg` not 7 finite values, limits above hard caps, non-finite numbers → `CalibrationError` whose message contains the field name.
  - `test_import_script_refuses_overwrite_without_force` and `test_import_script_writes_backup_with_force` (temp dirs; `--force` keeps `camera_pick.json.bak-<timestamp>`).
- [ ] **Step 2: Run** `python3 -m unittest tests.test_camera_pick_calibration -v` → FAIL (module missing).
- [ ] **Step 3: Implement** `calibration.py`, settings module and `scripts/import_camera_pick_calibration.py SRC [--dest PATH] [--force]` (validates with `load_calibration` before writing; default dest = settings path).
- [ ] **Step 4: Run** the same command → PASS.

### Task 2: Measurement summary

**Files:**
- Create: `kr810_gui/camera_pick/measurement.py`
- Test: `tests/test_camera_pick_measurement.py`

**Interfaces:**
- Consumes: `CameraPickCalibration.mm_per_px`; settings `MIN_VALID_FRAMES`, `MIN_CONF`, `MAX_SPREAD_MM`.
- Produces: `summarize(frames: list[dict], cal, *, not_before: float) -> Measurement(pixel: ndarray(2), spread_mm: float, valid: int, total: int, image: str|None)`; raises `MeasurementRejected(reason: str)`. Frame dict = worker frame `{captured_at, picks:[{x,y,source,conf,partial,disc_radius_px}], image?}`.

- [ ] **Step 1: Write failing tests**: 15 frames around (749.5, 321.9) ±0.3 px → pixel within 0.1 px of median, spread < 0.5; frames with `captured_at < not_before` are ignored and counted out (`test_old_frames_never_used`); 9 valid of 15 → rejected "9/15"; two whole discs in a frame → that frame invalid; all discs `partial` → rejected mentioning "partial"; spread 0.8 mm → rejected mentioning "spread"; `conf` 0.4 → invalid.
- [ ] **Step 2: Run** `python3 -m unittest tests.test_camera_pick_measurement -v` → FAIL.
- [ ] **Step 3: Implement** `summarize` (median per axis; spread = max ‖M·(pᵢ − median)‖).
- [ ] **Step 4: Run** → PASS.

### Task 3: Vision worker and client

**Files:**
- Create: `kr810_gui/vision/worker/__init__.py` (empty), `kr810_gui/vision/worker/camera_pick_worker.py`, `kr810_gui/vision/worker_client.py`, `tests/fixtures/fake_camera_pick_worker.py`
- Test: `tests/test_vision_worker_client.py`, `tests/test_camera_pick_worker_replay.py` (skipped unless `KR810_TEST_VISION_PYTHON` points to the vision venv)

**Interfaces:**
- Produces:
  - Worker CLI: `python -I camera_pick_worker.py --code-dir DIR [--replay IMG_DIR] [--focus N] [--camera-name C920]`; JSON lines in/out: `hello`, `measure {not_before, frames}`, `preview {on, fps}`, `quit`; replies carry the request `id`; every reply has `ok` and `error` when false; ultralytics output goes to stderr. Replay mode cycles images instead of the camera (offline demo/tests).
  - `VisionWorkerClient(python, worker_script, args, *, clock=time.monotonic)` with `start(timeout=120.0) -> dict` (hello reply), `measure(not_before: float, frames: int, timeout: float = 5.0) -> dict` (raises `WorkerError` on timeout/`ok:false`; kills the worker on timeout), `set_preview(on: bool, fps: float)`, `latest_preview() -> str|None`, `alive -> bool`, `stop()`.
- [ ] **Step 1: Write failing client tests** against the fake worker (modes via env var `FAKE_WORKER_MODE`): normal measure returns 15 frames; `hang` → `WorkerError("timeout")` and `alive` false afterwards; reply with a different `id` first then the right one → only the right one returned (`test_wrong_id_ignored`); `camera_missing` hello → `start` raises `WorkerError` containing "C920"; stale reply arriving after a kill is never returned by the next `measure` (`test_stale_reply_after_restart_ignored`).
- [ ] **Step 2: Run** `python3 -m unittest tests.test_vision_worker_client -v` → FAIL.
- [ ] **Step 3: Implement** client (reader thread + queue, per-request id, kill on timeout) and the worker (camera by name via `camera_device.camera_index`, focus lock via `camera_focus.set_ctrl`, MJPG 1280×720, `BUFFERSIZE=1`, reader thread keeping newest frame + `time.time()` stamp; `measure` waits for frames newer than `not_before`, runs `GraspPredictor` on each, saves the middle frame to the telemetry-provided temp dir).
- [ ] **Step 4: Run** client tests → PASS. Run `KR810_TEST_VISION_PYTHON=../webserver/.venv/bin/python python3 -m unittest tests.test_camera_pick_worker_replay -v` (replay of `../webserver/results/raw_20261207_185221.jpg`): pick ≈ (608.0, 360.5) ±1 px → PASS.

### Task 4: Architecture boundaries

**Files:**
- Modify: `tests/test_vision_architecture.py`, `tests/test_kinematics.py` (allowed users list only if Task 5 uses `check_linear_step`), `docs/VISION.md` (boundary section)
- Test: same files

- [ ] **Step 1: Add failing tests**: `test_only_task_and_core_import_camera_pick` (AST scan: importers of `kr810_gui.camera_pick` ⊆ {`kr810_gui/tasks/camera_pick.py`, `kr810_gui/application/core.py`}); `test_worker_client_used_only_by_application` (importers of `vision.worker_client` ⊆ {`application/core.py`, `offline/backend.py`, `ui/camera_pick_panel.py` for preview only}); `test_camera_pick_package_imports_numpy_only` (no Qt/ROS/MQTT/vision/robot imports).
- [ ] **Step 2: Run** `python3 -m unittest tests.test_vision_architecture tests.test_kinematics -v` → new tests FAIL until Tasks 5–7 exist; keep them and re-run after Task 7.
- [ ] **Step 3: Update** `docs/VISION.md` "Role" row: observe-only except the approved camera-pick path (link the spec).

### Task 5: CameraPickTask

**Files:**
- Create: `kr810_gui/tasks/camera_pick.py`
- Test: `tests/test_camera_pick_task.py`

**Interfaces:**
- Consumes: Task 1 `CameraPickCalibration`, `solve`; Task 2 `summarize`, `MeasurementRejected`; `RecordingMotion.move_joint(target, speed, name) -> (ok, reason)` and `.move_linear(pos, rot, speed, name, no_progress_timeout) -> (ok, reason)`; `check_linear_step(chain, joints_deg, delta_mm)` from `kinematics/motion_checks.py`.
- Produces: `CameraPickTask(motion, cal, *, measure, get_tcp_pose, get_joints, wait_settled, kord_live, line_check, aborted, on_event, clock=time.time)` where `measure(not_before: float, frames: int) -> list[dict]` (worker frames), `wait_settled() -> bool`, `kord_live() -> bool`, `line_check(start_joints_deg, delta_mm) -> LinearStepCheck` (existing type: `ok`, `reason`, `worst_condition`, `near_singular`; near-singular lines run at ≤ 10 mm/s); `run() -> TaskResult` (reuse `TaskResult`/`TaskEvent` from `tasks/pick_place.py`); step names `CAM_1_MOVEJOINT_CAPTURE`, `CAM_2_MEASURE`, `CAM_3_LIMITS`, `CAM_4_VERIFY_<n>`, `CAM_5_APPROACH`, `CAM_6_DESCEND`; success status `completed` with reason `"at pick position"`.
- [ ] **Step 1: Write failing tests** with fakes (fake motion moves a fake TCP exactly; fake `measure` returns frames computed from a true disc position via `px_per_mm`):
  - `test_happy_path_ends_at_pick`: disc at nominal + (−55.9, −16.4) → commands in order MoveJoint capture, MoveLinear verify (Z 390), MoveLinear approach (Z 195, 40 mm/s), MoveLinear pick (Z 95, 20 mm/s); final TCP within 0.3 mm of the disc XY; no gripper call exists in the API.
  - `test_measure_waits_for_settle_time`: `measure` called with `not_before` = time after `wait_settled` returned.
  - `test_refuses_wrong_capture_pose` (TCP 0.8 mm off) and `test_refuses_wrong_orientation` (yaw 0.7° off) → failure at `CAM_2_MEASURE`, no further motion.
  - `test_limit_x_and_y`: offset X 125 → refused at `CAM_3_LIMITS`; Y 26 → refused.
  - `test_verify_converges_in_two` and `test_verify_gives_up_after_three` (residual stays 1.5 mm) and `test_verify_residual_over_10mm_is_error`.
  - `test_abort_during_measure_no_motion_after`: `aborted()` turns true inside `measure` → result `aborted`, motion log unchanged after measure.
  - `test_motion_failure_stops`: verify MoveLinear returns `(False, "x")` → failure, no approach.
  - `test_singular_line_refused`: `line_check` returns not ok for the approach line → failure before that MoveLinear.
  - `test_linear_rotation_is_measured_capture_rpy`: every MoveLinear uses the RPY read at the capture pose.
- [ ] **Step 2: Run** `python3 -m unittest tests.test_camera_pick_task -v` → FAIL.
- [ ] **Step 3: Implement** the sequence from spec §4.4 with the Global Constraints values; emit `step_changed` events with Vietnamese messages for the GUI and `measurement` events carrying offset/residual/image.
- [ ] **Step 4: Run** → PASS.

### Task 6: Application integration and offline backend

**Files:**
- Modify: `kr810_gui/application/core.py` (new method + status keys), `kr810_gui/offline/backend.py` (replay worker wiring), `kr810_gui/settings/__init__.py` if settings are re-exported
- Test: `tests/test_camera_pick_core.py`, `tests/test_offline_camera_pick.py`

**Interfaces:**
- Consumes: Tasks 1, 3, 5.
- Produces: `RobotApplication.camera_pick_available() -> (bool, reason)`; `RobotApplication.camera_pick_to_grip() -> bool` (starts a task thread); `RobotApplication.camera_pick_worker_info() -> dict`; status keys `camera_pick_state` (`idle|running|done|error|aborted`), `camera_pick_step`, `camera_pick_reason`, `camera_pick_last` (offset, residual, pick tcp). Offline backend: `OfflineBackend(..., camera_pick_replay_dir=None)` starts the real worker in replay mode when given and the vision python exists, else a fake in-process measure.
- [ ] **Step 1: Write failing tests**:
  - `test_refused_when_flag_off`, `test_refused_when_app_disabled`, `test_refused_when_mqtt_job_armed`, `test_refused_when_jog_active`, `test_refused_with_invalid_calibration` (reason names the field), `test_refused_when_far_from_home_and_capture` (joints 10° from both → refused, Review Focus 1), `test_refused_when_worker_not_ready` (reason contains the worker error, Review Focus 3).
  - `test_abort_epoch_refuses_late_start` (ABORT between accept and thread start → no motion).
  - Offline e2e (`tests/test_offline_camera_pick.py`, `time_scale=50`, fake measure built from the real 20:59 pixel and the calibration): run ends `done`, TCP at pick within 0.5 mm, telemetry has `measurement` events; second case with offset 130 mm ends `error` at `CAM_3_LIMITS` with the robot at the capture pose.
- [ ] **Step 2: Run** `python3 -m unittest tests.test_camera_pick_core tests.test_offline_camera_pick -v` → FAIL.
- [ ] **Step 3: Implement**: claim kind `task` via `_try_acquire_command`, epoch capture like `run_phase1_pick_place`, start-pose gate via `check_start_pose` with candidates HOME and capture joints, `RecordingMotion` + telemetry cycle `camera_pick`, worker lifecycle (start on first use when flag on, stop in `shutdown`).
- [ ] **Step 4: Run** → PASS; then re-run Task 4 tests → PASS; then run the safety groups touched: `python3 -m unittest tests.test_p1_abort_trigger_race tests.test_p1_xyz_step tests.test_offline_backend -v` → PASS.

### Task 7: GUI tab "Camera gắp"

**Files:**
- Create: `kr810_gui/ui/camera_pick_panel.py`
- Modify: `kr810_gui/ui/main_window.py` (add tab when `CAMERA_PICK_ENABLED`; preview into `camera_view`)
- Test: `tests/test_ui_camera_pick_panel.py` (Qt offscreen, recording fake backend)

**Interfaces:**
- Consumes: Task 6 public methods and status keys.
- Produces: `CameraPickPanel(ros, parent=None)` with `widget`, `render(status)`, `run_button`, `step_labels`, `confirm_and_run()` (QMessageBox question; patched in tests).
- [ ] **Step 1: Write failing tests**: button disabled with the reason from `camera_pick_available()` (e.g. worker error text) and enabled when available + `app_enabled` + no command owner; confirm "No" → backend not called; "Yes" → `camera_pick_to_grip` called once; `render` shows step ●/✓/✗ and the last offset/residual; tab absent when the flag is off (`test_main_window_tab_only_when_enabled` via source/ctor check like `tests/test_ui_xyz_controls.py`).
- [ ] **Step 2: Run** `QT_QPA_PLATFORM=offscreen python3 -m unittest tests.test_ui_camera_pick_panel -v` → FAIL.
- [ ] **Step 3: Implement** panel (worker/calibration status, run button with confirmation text: limits, speeds, "robot sẽ tự di chuyển, gripper không đóng"), preview overlay (camera centre ◇, gripper centre ⊕, +X/+Y robot arrows — port the drawing of `webserver/robot_pick.py` into the panel module, Qt-side only).
- [ ] **Step 4: Run** → PASS.

### Task 8: Documentation and physical test plan

**Files:**
- Modify: `docs/ARCHITECTURE.md`, `docs/CONFIGURATION.md`, `docs/EXPERIMENT_PLAN.md`, `.env.example`

- [ ] **Step 1: Write** CONFIGURATION rows for `KR810_CAMERA_PICK`, `KR810_CAMERA_PICK_CALIBRATION`, `KR810_VISION_PYTHON`, `KR810_VISION_CODE_DIR`; ARCHITECTURE paragraph for `camera_pick/`, the worker and the task; EXPERIMENT_PLAN section **T7** with the four staged physical tests from spec §6 (measure only → stop at verify → stop at approach → full, 10 disc positions), each with expected result and a ☐ column.
- [ ] **Step 2: Verify** `python3 -m unittest tests.test_camera_pick_calibration tests.test_camera_pick_measurement tests.test_vision_worker_client tests.test_camera_pick_task tests.test_camera_pick_core tests.test_offline_camera_pick tests.test_ui_camera_pick_panel tests.test_vision_architecture -v` → all PASS (with `QT_QPA_PLATFORM=offscreen`).
