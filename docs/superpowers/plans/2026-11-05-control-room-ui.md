# Control Room Console UI Upgrade Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Restructure the PySide6 operator window so state, readiness and the decisive actions are always visible, without changing any robot, KORD, MQTT or safety logic.

**Architecture:** Presentation-only changes in `kr810_gui/ui/` (+ one cosmetic change in `visualization/viewer.py`). New pure helper modules (`readiness.py`, `progress.py`, `log_model.py`) turn the existing status dict and existing check functions into display rows; they are unit-tested without Qt. Widgets only render those rows.

**Tech Stack:** Python 3.10, PySide6 6.x, Qt style sheets (tokens in `ui/theme.py`), `unittest` with `QT_QPA_PLATFORM=offscreen`.

**Spec:** `.impeccable/critique/2026-11-05T07-35-37Z__kr810-gui-ui.md` (critique), `DESIGN.md`, `PRODUCT.md`, user brief of 2026-11-05 (8 priorities + constraints).

## Status (2026-11-05)

**Implemented** on `feature/ui-control-room` (`156895b`…`10ae42c`), Tasks 1–7 complete. Offline suite 283 tests OK (`scripts/check_project.sh`). Impeccable critique 25/40 → 30/40. Final whole-branch review: no Critical; four findings fixed with regression tests. No change under `application/`, `robot/`, `kord/`, `mqtt/`, `tasks/`, `settings/`.

Deviations from this plan (rulings): painted `StatusMark`/`StatusChip` replace text glyphs; run-conditions rows collapse when all pass; log auto-collapses below 800 px; stale joint feedback shows the start-pose row as *pending*; window-size checks are screenshot checks, not unit tests.

Open (not done): 3D overlay of A/A'/B/B' and targets (needs VTK on the lab machine); Vietnamese text for backend reasons (backend change, needs approval); keyboard shortcuts; bundled Inter / JetBrains Mono fonts; full text of older multi-line log entries; raw step code in the history tooltip; DONE→ERROR stepper state.

## Global Constraints

- Keep the PySide6 architecture: GUI delegates to `RobotApplication`; cross-thread updates only through Qt signals.
- Do not change `application/`, `robot/`, `kord/`, `mqtt/`, `tasks/`, `settings/motion.py`, HOME, limits or taught-point data.
- Readiness rows may only show results of checks that already exist: `status["app_enabled"]`, `status["kord_live"]`, `status["system_state_age"] <= STATE_STALE_SEC`, `status["mqtt_connected"]`, process phase via `start_blocked`-equivalent states, taught-point badges, `validate_vertical_pair`, `ros.check_start_pose`. Preflight-only checks (MoveJoint/MoveLinear/gripper services) are shown as "kiểm tra khi bắt đầu", never as ✓.
- Never show an aggregate "an toàn"/"safe" claim. Summary wording is about *software* conditions only.
- No Fault Red fills on buttons; ABORT stays Hold Amber; state always written in words.
- Tests: only offline (`QT_QPA_PLATFORM=offscreen python3 -m unittest discover -s tests`). Never run `main.py` / `run_phase1.sh`.
- Copy for operators in Vietnamese; raw backend codes go to tooltips.

## Review Focus

1. Status dict missing keys (older backends, first tick before any state) → every renderer must fall back to "—"/pending, never crash. Test: `evaluate_readiness({})`, `cycle_progress({})`.
2. `check_start_pose` absent or raising → readiness row shows "không kiểm tra được", not ✓. Test in readiness.
3. ERROR/ABORTED with `process_step` = `PREFLIGHT_*` → preflight row marked failed, steps 1–5 pending. Test in progress.
4. Window at minimum size 1120×680 → Start/RESET footer still visible (manual screenshot check at 1280×720, 1500×900, 1120×680).
5. Log flooding (3000-line cap, multi-line exception) → one entry per call, first line shown, filter does not lose entries. Test in log_model.

---

### Task 1: Theme fixes and DESIGN.md consistency
**Files:** Modify `kr810_gui/ui/theme.py`, `kr810_gui/ui/mqtt_panel.py`, `kr810_gui/ui/teach_controls.py`, `kr810_gui/visualization/viewer.py`; Create `kr810_gui/ui/assets/arrow_up.svg`, `arrow_down.svg`; Test `tests/test_ui_theme.py`.
- Busy state moves to a cyan tint so "running" ≠ Signal Blue "selected".
- Horizontal scrollbar, spinbox arrows (SVG via absolute path), `button[variant="reset"]`, enable toggle ON as outline, `QLabel#Caption`, `QLabel#StepRow[state=…]`.
- `install_vietnamese_dialog_buttons(app)`: a `QTranslator` subclass mapping `QPlatformTheme` "&Yes"/"&No"/"OK"/"Cancel" → "&Có"/"&Không"/"OK"/"Hủy".
- "Áp dụng && lưu"; teach-guide step chip no longer clipped; viewer fallback uses neutral colors (no theme import needed) and Vietnamese copy, detail in tooltip.
- Tests: style sheet contains `QScrollBar:horizontal`, `up-arrow`, `variant="reset"`; translator returns "&Có" for ("QPlatformTheme","&Yes").

### Task 2: Readiness model + panel
**Files:** Create `kr810_gui/ui/readiness.py`; Modify `kr810_gui/ui/process_controls.py`; Test `tests/test_ui_readiness.py`.
- `Check(key, label, state, detail)`; `state ∈ {"ok","bad","warn","pending"}`.
- `evaluate_readiness(status, points_ready: dict[str,bool], geometry: dict[str,tuple[bool,str]], start_pose: tuple[bool,str]|None, mode: str) -> list[Check]` rows in order: `enable, robot_state, kord, points, geometry, start_pose, task, mqtt (mode=="mqtt" only), services (always pending)`.
- `summarize(checks) -> (state, text)`: "Đủ điều kiện phần mềm để bắt đầu" only if every non-pending row is ok; else "Còn N điều kiện chưa đạt".
- ProcessControls caches taught points (refreshed in `_refresh_phase1_ready_label`), computes geometry with `validate_vertical_pair`, start pose with `ros.check_start_pose` (guarded), renders a "Điều kiện chạy" card at the top of the tab.

### Task 3: Five-step progress model + stepper
**Files:** Create `kr810_gui/ui/progress.py`; Modify `kr810_gui/ui/status_panel.py`; Test `tests/test_ui_progress.py`.
- `step_index(state_or_step) -> int|None` (`PREFLIGHT_*`/`STARTING`/`MQTT_ROBOT_TASK` → 0; `STEP_n_*` → n).
- `cycle_progress(status, direction_hint="A_TO_B") -> list[StepRow]`, `StepRow(index, title, state, detail)` with 6 rows (preflight + 5); states pending/busy/ok/bad; terminal ERROR/ABORTED marks the row of `process_step` bad; DONE marks all ok.
- `describe_process_error(step, error) -> (headline_vi, raw)`.
- Status column: pill + Vietnamese step line + banner (Vietnamese headline, raw in tooltip) + stepper; raw state only in tooltip. Per-step durations measured in the UI from status timestamps, labelled as display timing.

### Task 4: Header connection chips
**Files:** Modify `kr810_gui/ui/main_window.py`, `kr810_gui/ui/status_panel.py`; Test extend `tests/test_ui_progress.py` → `tests/test_ui_status_render.py`.
- Pure `connection_chips(status) -> dict[key, (text, state, tooltip)]` for `ros` (SystemState age vs `STATE_STALE_SEC`), `kord` (`kord_live`, joint source/age), `mqtt`, `tp` (Master Speed, info only, idle state).
- Header: ROS 2 · KORD · MQTT · TP chips, offline chip, enable toggle (outline when ON), ABORT + caption "Không phải E-STOP".

### Task 5: Layout restructure with pinned action footer and cell view
**Files:** Modify `kr810_gui/ui/main_window.py`, `kr810_gui/ui/process_controls.py`; Create `kr810_gui/ui/cell_view.py`; Test `tests/test_ui_layout.py`.
- `ProcessControls.build_panel()` returns a container (parent = gui) = scroll area (config cards) + fixed footer (`start_button`, `start_hint`, `reset_button`). RESET becomes `variant="reset"`, size lg, when the process needs reset; ghost sm otherwise.
- `CellView(QWidget)`: segmented `3D | Camera`, `QStackedWidget`; `add_view(key, title, widget)`, `set_view(key)`.
- `CameraView(QWidget)`: `set_frame(QImage)`, `set_detections(list[Detection])`, `set_source_status(text, state)`, paints frame + boxes in `paintEvent`; empty state copy says vision is observer-only and not configured. `Detection(label, confidence, x, y, w, h)` normalized 0..1.
- Status column scrolls if needed; feedback detail rows move to chip tooltips.
- Test: footer widgets are not inside the scroll area; CameraView accepts frame + detections without error; CellView switches views.

### Task 6: Log model + panel, history polish
**Files:** Create `kr810_gui/ui/log_model.py`; Modify `kr810_gui/ui/main_window.py`, `kr810_gui/ui/history_panel.py`; Test `tests/test_ui_log_model.py`, extend `tests/test_history_panel.py`.
- `classify(text) -> "error"|"warn"|"ok"|"info"`; `LogModel(max_entries=3000)`: `add(text, when) -> LogEntry`, `visible(filter_key) -> list[LogEntry]`, filters `all`, `issues` (warn+error).
- Log card: filter segmented "Tất cả | Cảnh báo & lỗi", colored level marker, first line only for multi-line text (full text kept in entry).
- 3D load failures log one line.
- History: columns fit (no horizontal scroll), result column colored by state, telemetry path shortened with `~` + tooltip.

### Task 7: Verification
- Full offline suite; screenshots at 1280×720, 1500×900, 1120×680 (idle, running, aborted, MQTT tab, history, teach dialog); compare with `before/`.
- Update DESIGN.md (busy tint, new components) + sidecar; re-run `/impeccable critique`.
