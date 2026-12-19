# UI Hardening Before Camera + YOLO — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Close the open UI issues left by the Control Room Console upgrade so the GUI is a stable base for the Camera + YOLO integration.

**Architecture:** UI-only (`kr810_gui/ui/`). Every new display decision reads structured fields the application already emits (`joint_feedback_age`, `mqtt_flow_state`, `mqtt_flow_last_event`, `mqtt_flow_process`). No backend change; a backend proposal is written separately for approval.

**Tech Stack:** Python 3.10, PySide6, VTK 9, unittest offscreen.

**Spec:** user brief 2026-11-05 (7 items); `docs/superpowers/plans/2026-11-05-control-room-ui.md` Status/Open list; `.impeccable/critique/2026-11-05T08-32-16Z__kr810-gui-ui.md`; DESIGN.md; AGENTS.md.

## Status (2026-11-05) — complete

**Implemented** on `feature/roadmap-phases` (`6f2ace2`…HEAD). Offline suite 304 tests OK (`scripts/check_project.sh` exit 0). Real VTK verified on the offline backend at 1500×900 and 1280×720; offscreen runtime smoke run without tracebacks. Critique 30 → 31/40.

Final review: 1 Critical + 1 Important (stale `mqtt_flow_*` fields across cycles) fixed with regression tests; the three deferred minors were then fixed as well (start-pose cache vs freshness change, unreadable `joint_feedback_age`, viewer constants). `tests/test_ui_backend_contract.py` pins the UI staleness rules to `RobotApplication._joint_state_is_fresh` / `_state_is_fresh` at the `STATE_STALE_SEC` boundary. No backend change.

Pending owner approval (backend): `docs/proposals/2026-11-05-structured-start-pose-result.md`; a per-cycle MQTT job id or clearing `mqtt_flow_*` at job end; a Vietnamese reason catalogue.

## Global Constraints

- No change under `kr810_gui/application/`, `robot/`, `kord/`, `mqtt/`, `tasks/`, `settings/`, `ros/`, `ros_node.py` without explicit approval.
- Display only: never alter start/abort/reset/confirmation behaviour or gate decisions.
- No commands to a real robot, KORD or broker; GUI runs only against `OfflineBackend` with a sandbox.
- Taught-point data untouched (`~/.config/kr810_control/phase1_points.json` never read or written).
- Offline suite after every change; one commit per finished task; no push.

## Review Focus

1. `mqtt_flow_last_event == "CONVON_PUBLISH_FAILED"` while `process_state == "ERROR"` → steps 0–5 ok, completion row bad.
2. Robot-only cycles (`mqtt_flow_process == ""`) → completion row hidden; existing six-row behaviour unchanged.
3. `joint_feedback_age` missing / `None` / > `STATE_STALE_SEC` → start-pose row pending without reading the backend message text.
4. Log entry expanded, then the filter changed or the cap reached → expansion state survives or is dropped without errors.
5. History rows without `failed_step` or `reason` → tooltip empty, no "None".

---

### Task 1: Completion-publish failure in the stepper and banner
**Files:** `kr810_gui/ui/progress.py`, `kr810_gui/ui/progress_panel.py`, `kr810_gui/ui/status_panel.py`; tests `tests/test_ui_progress.py`, `tests/test_ui_status_column.py`.
- `COMPLETION_FAILED_EVENT = "CONVON_PUBLISH_FAILED"` (mirrors `MqttWorkflow.on_done_published`).
- `cycle_progress(status, ...)` returns a 7th row (index 6, "Gửi tín hiệu hoàn tất") only when `status["mqtt_flow_process"]` is non-empty: pending / ok (`mqtt_flow_state == "DONE"`) / bad (failed event). With the failed event and `process_state == "ERROR"`, rows 0–5 are ok.
- `describe_process_error(state, step, error, flow_event="")` → "Robot đã hoàn tất, nhưng gửi tín hiệu hoàn tất MQTT thất bại" for the failed event.

### Task 2: Structured stale-feedback detection for the start-pose row
**Files:** `kr810_gui/ui/readiness.py`; test `tests/test_ui_readiness.py`; proposal `docs/proposals/2026-11-05-structured-start-pose-result.md`.
- Remove `STALE_FEEDBACK_PREFIX`. `_start_pose(start_pose, status)` returns pending "Thiếu phản hồi khớp" when `joint_feedback_age` is missing, `None` or `> STATE_STALE_SEC` (same quantity `RobotApplication._joint_state_is_fresh` uses), regardless of the message.
- Proposal (not implemented): `check_start_pose_result()` returning a frozen dataclass with `reason ∈ {OK, NO_FRESH_FEEDBACK, NOT_AT_START_POSE}`, `nearest`, `error_deg`, `limit_deg`; `check_start_pose()` keeps its `(ok, message)` contract.

### Task 3: Viewable multi-line log entries
**Files:** `kr810_gui/ui/log_panel.py`; test `tests/test_ui_log_model.py`.
- View becomes a `QTextBrowser` (objectName `Log`, links not opened externally). Multi-line entries render a link `(+n dòng)` with href `entry:<id>`; clicking toggles that entry's full text (extra lines indented, muted). `LogPanel.toggle_entry(entry_id)`, `LogPanel.expanded_ids()`.
- `LogEntry` gains a stable integer `id` assigned by `LogModel.add`.

### Task 4: Raw failed step in the history tooltip
**Files:** `kr810_gui/ui/history_panel.py`; test `tests/test_history_panel.py`.
- Column 5 tooltip: `"<raw step>\n<reason>"` (each part only when present).

### Task 5: VTK 3D view and resolution check
- Run the offline GUI on the real display (xcb, sandbox, offline backend only) with VTK enabled; capture the 3D view via `vtkWindowToImageFilter` and the window via `grab()` at 1280×720 and 1500×900; fix any layout issue found (UI only).

### Task 6: Impeccable critique and readiness assessment for Camera + YOLO
- Re-run critique on `kr810_gui/ui`; update DESIGN.md if components changed; write the assessment in the final report.
