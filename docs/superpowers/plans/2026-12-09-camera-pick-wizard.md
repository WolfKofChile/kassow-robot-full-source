# Camera Pick Wizard + New Overlay Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Let the operator recalibrate the camera pick inside the robot app (draft → review → save with backup → mandatory verification) and show the camera centre / gripper axis / reference point clearly in both apps.

**Architecture:** Pure NumPy/stdlib helpers in `kr810_gui/camera_pick/` (storage, scale fit, overlay geometry); motion sequences for the wizard in `kr810_gui/tasks/camera_pick_wizard.py` (same fake-testable style as `CameraPickTask`); wizard commands, limits suggestion and verified flag in `application/core.py`; UI in `ui/camera_pick_panel.py`; the webserver app reuses `kr810_gui.camera_pick` for drawing.

**Tech Stack:** Python 3.10, NumPy, PySide6 (app), OpenCV (webserver venv), unittest.

**Spec:** `docs/superpowers/specs/2026-12-09-camera-pick-wizard-design.md` (approved 2026-12-09), on top of `2026-12-08-camera-pick-design.md`.

## Global Constraints

- The app writes the calibration only on "Lưu hiệu chuẩn" and "Gripper đồng tâm — xác nhận", always after a timestamped backup (`<name>.bak-YYYYmmdd_HHMMSS`).
- `verified` missing in a file = true; a wizard save writes `verified: false`.
- Capture pose from current robot: settled, live KORD, tool axis ≤ 2° from vertical, exactly one whole disc in view; marks scale measurement as required.
- Pick pose: settled, live KORD, RPY within 0.5° of the draft capture RPY.
- Reference: 15 frames, ≥ 10 valid, spread ≤ 0.5 mm (existing `summarize`), no background gate; background = saved middle frame.
- Scale: moves +10 X, −10 X, +10 Y, −10 Y at capture Z, 10 mm/s, back to capture between moves; fit residual ≤ 1 px, scale 0.2–0.6 mm/px, axes 80–100° apart.
- Suggested limits: per direction, 5 mm steps up to hard caps (200 / 40 mm); valid while verify, approach and descend lines pass `check_linear_step` with worst condition ≤ 27; corners re-checked.
- Overlay points: camera centre = image centre; gripper axis = `ref − A·(C − N)`; reference ⊕; robot +X/+Y directions = `−A·e`.
- Session rules: no commits; run only the listed test modules; never touch `phase1_points.json`; fakes/temp files only in tests.

## Review Focus

1. Operator moves the robot (or the disc) between wizard steps 2 and 3 → step 3 must re-check that the gripper left the pick pose straight up only (MoveLinear from the recorded pick XY) and refuse if the current TCP is not within 0.5 mm of the recorded pick pose when step 3 starts (test in Task 4).
2. ABORT during the scale measurement → no further moves, draft keeps reference data, scale stays unset (test in Task 4).
3. Save pressed twice / with an incomplete draft (no reference, or scale required but missing) → refused with the missing item named (test in Task 5).
4. Confirm-verified pressed without a completed run since the save → refused (test in Task 5).
5. Calibration file replaced on disk between save and verification (e.g. import script) → verification refers to the file loaded at run time; confirming writes only the `verified` field of the current file (test in Task 1).

---

### Task 1: Storage + verified flag

**Files:** Create `kr810_gui/camera_pick/storage.py`; modify `kr810_gui/camera_pick/calibration.py`, `scripts/import_camera_pick_calibration.py`; test `tests/test_camera_pick_storage.py`.

**Interfaces — Produces:**
- `install_calibration(data: dict, dest: Path, background_photo: Path, *, force: bool) -> Path` (validates in a temp dir with `load_calibration`, backs up an existing dest, copies the photo to `camera_pick_background<ext>` next to dest, writes JSON; raises `CalibrationError`/`FileExistsError`).
- `set_verified(path: Path, value: bool) -> None` (backup, rewrite only the `verified` field).
- `CameraPickCalibration.verified: bool`.

- [ ] Tests: install writes json+photo and backup on force; refuses existing without force; refuses invalid data (dest untouched); `set_verified` keeps every other field and makes a backup; loader `verified` default True, false when written false; import script still passes `tests.test_camera_pick_calibration`.
- [ ] Run `python3 -m unittest tests.test_camera_pick_storage tests.test_camera_pick_calibration` → FAIL, implement, → PASS.

### Task 2: Scale fit + overlay geometry

**Files:** Create `kr810_gui/camera_pick/scale_fit.py`, `kr810_gui/camera_pick/overlay.py`; test `tests/test_camera_pick_scale_overlay.py`.

**Interfaces — Produces:**
- `fit_px_per_mm(moves_mm, pixels, ref_pixel) -> ScaleFit(px_per_mm: ndarray(2,2), mm_per_px: ndarray(2,2), residual_px: float, scales_mm_per_px: (float, float), axes_angle_deg: float)`; model `pixel = ref + A·move`; `check_scale(fit) -> str|None` (reason or None) with the Global Constraints bounds.
- `overlay_points(cal, disc_pixel=None, image_size=(1280, 720)) -> dict` keys `camera_centre, gripper_axis, reference, x_dir, y_dir, fixed_move_mm, disc, offset_mm, pick_tcp, verified`.

- [ ] Tests: the 07/12 shots (base (607.6, 361.8); +10 X (634.2, 361.2); −10 X (582.0, 361.8); −10 Y (608.7, 389.7); +10 Y (607.5, 335.1)) give A ≈ [[2.609, −0.061], [−0.030, −2.730]] (±0.01) and residual < 1 px; noisy synthetic data within tolerance; `check_scale` rejects scale 0.9 mm/px, skewed axes (60°), residual 3 px; overlay with v3 values (ref (905.6, 330.5), N (41.22, −791.59), C (142.03, −707.97), A = [[2.6844, 0.0226], [−0.0280, −2.7587]]) gives gripper axis (633.1, 564.0) ±0.2 and fixed move (−100.8, −83.6).
- [ ] FAIL → implement → PASS.

### Task 3: Wizard motion sequences

**Files:** Create `kr810_gui/tasks/camera_pick_wizard.py`; modify `tests/test_vision_architecture.py` (allowed importers += `tasks/camera_pick_wizard.py`); test `tests/test_camera_pick_wizard_task.py`.

**Interfaces — Consumes:** `summarize`, `fit_px_per_mm`, `check_scale`; motion API `move_joint/move_linear`; same callables as `CameraPickTask` (`measure(not_before, frames, background=False)`, `get_tcp_pose`, `get_joints`, `wait_settled`, `kord_live`, `line_check`, `aborted`, `on_event`, `clock`).
**Produces:** `WizardMotions(motion, *, …same callables…)` with
- `capture_reference(pick_tcp, pick_rpy, approach_z, capture_joints, capture_tcp) -> ReferenceResult(pixel, spread_mm, image)` (precheck TCP within 0.5 mm of pick_tcp; MoveLinear up to approach_z; MoveJoint capture; measure);
- `measure_scale(capture_tcp, rot, ref_pixel) -> ScaleFit` (4 moves at 10 mm/s, measure each, return to capture, fit, check);
- both raise `WizardStop(step, reason)` on any failed gate; aborted → reason "aborted".

- [ ] Tests (fakes as in `tests/test_camera_pick_task.py`): reference happy path order (up, joint, measure); refused when TCP not at pick pose (Review Focus 1); disc covered (0 valid frames) refused; scale happy path recovers the fake A; ABORT after second move → stop, no further moves (Review Focus 2); a move failure stops.
- [ ] FAIL → implement → PASS (+ `tests.test_vision_architecture`).

### Task 4: Wizard commands in the application

**Files:** Modify `kr810_gui/application/core.py`; test `tests/test_camera_pick_wizard_core.py`.

**Produces:** `camera_pick_wizard_start() -> (ok, reason)`, `camera_pick_wizard_cancel()`, `camera_pick_wizard_state() -> dict` (`active, draft{capture, pick, reference, scale, background}, needs_scale, busy, message, suggested_limits, comparison`), `camera_pick_wizard_set_capture_pose() -> (ok, reason)`, `camera_pick_wizard_set_pick_pose() -> (ok, reason)`, `camera_pick_wizard_capture_reference() -> bool` (task thread), `camera_pick_wizard_measure_scale() -> bool` (task thread), `camera_pick_wizard_save(limits=None) -> (ok, reason)`, `camera_pick_confirm_verified() -> (ok, reason)`; status keys `camera_pick_verified`, `camera_pick_wizard_busy`; suggested limits via `_camera_pick_suggest_limits(draft)` using `check_linear_step` (≤ 27).

- [ ] Tests on the offline backend with the fake camera: full wizard (pick pose → reference → scale → save) writes a valid file with `verified: false` and backup; set capture pose refused when tool tilted 3°; save refused without reference / with required-but-missing scale (Review Focus 3); confirm refused before a completed run, accepted after one and writes `verified: true` (Review Focus 4); runs allowed while unverified; suggested limits for the v4 geometry are one-sided (+X small, −X large).
- [ ] FAIL → implement → PASS; also `tests.test_camera_pick_core tests.test_camera_pick_task`.

### Task 5: Panel UI + new overlay (robot app)

**Files:** Modify `kr810_gui/ui/camera_pick_panel.py`; test `tests/test_ui_camera_pick_panel.py`.

- [ ] Tests: wizard buttons enabled by step (pick pose before reference; scale enabled after reference; save after reference [+scale if required]); each motion step asks for confirmation; review table shows old/new values; unverified → run button text contains "CHƯA KIỂM CHỨNG" and "Gripper đồng tâm — xác nhận" enabled only when `camera_pick_state == "done"`; `draw_overlay` places the gripper-axis marker at `overlay_points(...)["gripper_axis"]` (pixel check on a blank image).
- [ ] FAIL → implement → PASS.

### Task 6: Webserver app overlay + shared calibration

**Files:** Modify `../webserver/robot_pick.py`, `../webserver/metal_disc_tkinter.py` (label/file source only).

- [ ] Make `robot_pick.py` load `~/.config/kr810_control/camera_pick.json` through `kr810_gui.camera_pick.calibration.load_calibration` (repo path added to `sys.path`; fallback to the local file), draw with `overlay_points` (same markers/labels as Task 5, OpenCV), show "CHƯA KIỂM CHỨNG".
- [ ] Verify: render the 10:29 and 11:36 photos with the vision venv python; gripper axis marker at the same pixel as the robot app's `overlay_points`; `py_compile` both files.

### Task 7: Docs

- [ ] CONFIGURATION (wizard, `verified`), ARCHITECTURE (wizard + overlay modules), EXPERIMENT_PLAN T7.8 (full wizard on the current workspace vs v4), spec status → implemented.
- [ ] Final: run all camera-pick, vision, safety-gate, P1 and offline test modules listed in Task 8 of the phase-1 plan plus the new ones → PASS.
