# Calibration check, one-pass calibration, two grips — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** implement the approved spec: live mold overlay, in-app calibration check + camera-shift comparison, one-pass disc+mold calibration, separate export/import grips (option B).

**Architecture:** pixels and image maths stay in the vision worker (new `compare` command, preview `place`); every decision in `RobotApplication` helpers (`application/calibration_check.py`, `application/camera_pick_combined.py`, `ProcessControl`); motion sequences as task classes in `tasks/`; Qt only displays and asks. Execution: native, one merged operator test session afterwards (user, 2026-12-16).

**Tech Stack:** Python 3.10, PySide6, numpy; worker: OpenCV in the vision venv.

**Spec:** `docs/superpowers/specs/2026-12-16-calibration-check-and-grips-design.md`

## Global Constraints

- No robot motion, gripper, MQTT or camera from repository work; offline backend + fakes only. Do not read `phase1_points.json`.
- Every motion button: operator confirmation (default No), APP ENABLE, one robot owner, abort epoch, KORD arrival; refused while "may be holding" unless the step needs the item (spec §5.3 trial).
- Checks never write calibration, tray or cell files. Check log: `KR810_CALIBRATION_CHECK_DIR` (default `~/.local/share/kr810_control/calibration_checks`).
- Thresholds (settings constants): background ≤ 3 px / ≥ 0.7; scale check ±20 mm, pass ≤ 1.0 mm; repeat 5×; take offset |≤ 20| mm, slot XY ≤ 2 mm, rot ≤ 2°; touch = predicted ± 5 mm; release = touch .. touch + 10; warn > 2 mm from prediction; trial stop = predicted + 10 mm.
- Export behaviour unchanged (compare motion commands in a test). Targeted tests only; no commits.

## Review Focus

1. Positive take offset (item hangs lower): every height while holding with the tray grip is raised by the offset — test in Task 6.
2. Offset re-taught after the release height was taught → import refused until re-taught — test in Task 6.
3. History with several backups sharing one `created` and backups without a background photo → one row, no crash — test in Task 2.
4. On-site check with nothing in view → still reports the background — test in Task 3.
5. One-pass save fails validation for the mold → neither file written — test in Task 5.

---

### Task 1: Live mold overlay
**Files:** `vision/worker/camera_pick_worker.py` (preview message `"place"`: newest whole mold), `vision/worker_client.py` (`latest_preview_place()`), `application/core.py` (`camera_pick_preview_place()`, `camera_pick_mold_overlay(pixel, live=True)` → `{"mold", "mold_from_camera_mm"|None, "note"}`), `ui/camera_pick_panel.py` (`draw_mold(image, mold_overlay, radius)`, smoothing like the disc), tests `test_ui_camera_pick_panel`, `test_camera_pick_core`.
- [ ] mm only with a mold calibration and the robot at capture Z/orientation; else pixel + note. "Vật lệch tâm khuôn" when both seen.

### Task 2: Worker compare + calibration history
**Files:** worker `compare` command (`{"cmd":"compare","reference":path,"images":[...],"rows":[a,b]}` → `{"results":[{"shift_px":[dx,dy],"match":m}|{"error":...}]}`), client `compare(reference, images, rows)`, new `camera_pick/history.py` (`calibration_history(path) -> list[dict]` rows: created, reference_pixel, px_per_mm, residual_px, verified, background path; dedupe by `created`, background = `.bak` stamped at the next save, current = live file), core `camera_calibration_history(target)` adding shift vs current via the worker (cached by file versions). Tests: `tests/test_camera_pick_history.py`.

### Task 3: Calibration checks (application + task)
**Files:** `settings/camera_pick.py` (CHECK_SCALE_MOVE_MM=20, CHECK_SCALE_PASS_MM=1.0, CHECK_REPEATS=5, CHECK_DIR), `tasks/calibration_check.py` (`CheckMotions.on_site/scale/repeat`), `application/calibration_check.py` (`CalibrationCheck(app)`: `on_site(target)`, `scale(target)`, `repeat(target)`, `state()`, JSONL log + copied photos), core wiring + status key `calibration_check`. Tests: `tests/test_calibration_check.py` on the offline backend with the fake camera.

### Task 4: Check / comparison / method UI
**Files:** new `ui/calibration_check_panel.py` (`CalibrationCheckPanel(ros)` with `render(status)`, strip compare drawn with QImage, history table, method box), added to the camera tab. Tests: `tests/test_ui_calibration_check_panel.py`.

### Task 5: One-pass disc + mold calibration
**Files:** `camera_pick/measurement.py` (`summarize_pair` → (disc, mold) measurements, mold may be occupied), `tasks/camera_pick_wizard.py` (`measure_pair`, `measure_scale_pair`), `camera_pick/storage.py` (`install_calibrations(items)`: validate all, then write all), new `application/camera_pick_combined.py` (`CombinedWizard`: start, set_pick_pose, capture_reference, scale_plan, measure_scale, capture_empty_mold, save, cancel, state), core wiring (`camera_combined_*`, busy, status key `camera_combined_wizard`), UI card in the camera tab. Tests: `tests/test_camera_combined_wizard.py`.

### Task 6: Two grips (option B)
**Files:** new `processes/import_grip.py` (`ImportGrip(path)`: take_offset_mm, touch/release, `drop_ready()`), `settings/process.py` constants, `ProcessControl`: `teach_take_offset(slot)`, `test_slot(name, part="place"|"take")`, `import_trial()`, `import_drop_heights()`, `step_import_height(delta)`, `save_import_touch()`, `save_import_release()`, prepare/gate for import; `tasks/process.py` (`take_offset_mm`, `release_z_mm`, extra clearance, `stop_above_mold` trial); UI: tray boxes Z đặt/Z lấy + teach/test buttons, new "Độ cao thả khi Nhập" card replacing the old height card. Tests in `test_process_offline.py`, `test_processes.py`, `test_ui_process_panels.py`.

### Task 7: Docs and test list
`docs/EXPERIMENT_PLAN.md` (T9.1–T9.9 merged order), `docs/CONFIGURATION.md`, `docs/APP_OVERVIEW.md`, memory.
