# Đợt 1: Giao diện rút gọn, thanh tốc độ, "Đi tới" — Implementation Plan

> **For agentic workers:** executed natively in this session (superpowers:executing-plans). Steps use checkbox syntax.

**Goal:** Put the approved trimmed UI, the easy speed row and the manual "Đi tới" (J1–J7 / XYZ) into the real app.

**Architecture:** `robot/go_to.py` holds pure checks and the leg plan; `application/core.py` gates and runs the moves with the existing `MotionController`; `ui/manual_panel.py` replaces the three jog/step cards. The trimmed UI is ported from the approved mock-up.

**Spec:** `docs/superpowers/specs/2026-12-11-manual-go-to-design.md` (and the trimmed-UI demos 1–9).

## Global Constraints
- Max 300 mm per axis, target Z >= 90 mm, joint 1–30 deg/s (default 10), XYZ 1–50 mm/s (default 20); refuse, never clamp.
- `check_linear_path(..., max_samples=600)`; near-singular (>= 17) speed is min(chosen, 10 mm/s).
- Start moved > 1 mm or > 0.5 deg since the press: refuse. No MQTT. No `move_point`.
- No commits; targeted test modules only; nothing that moves the robot or opens the camera/broker.

## Review Focus
- DỪNG TÁC VỤ during leg 1 must prevent leg 2 (test in Task 1).
- A live status update must not overwrite a typed box, and an untouched box must stay the press-time value (Task 3).
- A jog button must keep press-and-hold + dead-man behaviour after moving into the new card (Task 3).
- Mouse wheel over a box while scrolling must change nothing (Task 2).
- Comma decimals ("30,5") must mean 30.5, never 305 (Task 3).

### Task 1: go-to backend
Files: `settings/motion.py`, create `robot/go_to.py`, modify `application/core.py`, tests `tests/test_go_to.py`, `tests/test_go_to_core.py`.
Produces: `check_joint_target(target, speed) -> (ok, reason)`, `check_xyz_target(current, target, speed) -> (ok, reason)`, `plan_legs(current, target) -> list[(x, y, z)]`; `RobotApplication.go_to_joints(target, speed, start_joints)` and `go_to_xyz(target, speed, start_pos, start_rot)` -> `(ok, reason)`.
- [ ] failing tests, implement, pass

### Task 2: trimmed UI + speed row
Files: every `kr810_gui/ui/*.py` that differs in the mock-up, create `ui/speed_row.py`; update the UI tests.
Produces: `speed_row(text, box, step) -> QWidget`, `preset_row(parent, boxes, presets) -> QHBoxLayout`.
- [ ] port, tests for wheel/slider/presets, fix changed-text tests

### Task 3: Manual tab
Files: create `ui/manual_panel.py`, modify `ui/main_window.py`, `ui/status_panel.py`; delete `ui/xyz_controls.py` once unused; tests `tests/test_ui_manual_panel.py`.
- [ ] failing tests, implement, pass

### Task 4: docs + verification
`docs/EXPERIMENT_PLAN.md` T7.15–T7.19, `APP_OVERVIEW.md`, `ARCHITECTURE.md`; flake8; render the real UI and look at it.
