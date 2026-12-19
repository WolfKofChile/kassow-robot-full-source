# Lấy khuôn ra / trả khuôn về kho — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** EXPORT and IMPORT both send `export` at the start and `RFID` → `import` → CONVON after the list completes.

**Architecture:** `Warehouse` splits its commands into fetch (start) and return (end). `RunPlan` carries both. The start
path keeps `_send_messages` for the fetch list. `_run_task`'s success branch sends the return list while the workflow
is still ROBOT_TASK, then hands over to the existing `_task_completed` (CONVON). Failure there goes through
`_task_failed`, so no CONVON.

**Tech Stack:** Python 3, PySide6, unittest/pytest offline backend (loopback broker).

**Spec:** `docs/superpowers/specs/2026-12-19-warehouse-return-tray-design.md` (amends `2026-12-18-warehouse-cell-commands-design.md`)

## Global Constraints

- Command format unchanged: export `0{station}20{cell}0000`, RFID `0000{cell}0000`, import `0{station}100000{cell}`.
- Gap between RFID and import stays `WAREHOUSE_MESSAGE_GAP_SEC` (0.5 s).
- End order is RFID → import → CONVON. Nothing at the end unless the list completed.
- "Kho tự gửi lệnh" and "Chạy ngay" behave exactly as before.
- Operator text in Vietnamese. Never publish to a real broker from tests (offline loopback only).
- Test command: `QT_QPA_PLATFORM=offscreen python3 -m pytest -q -p no:cacheprovider`. Baseline: 3 known failures
  (test_trigger_and_completion_use_the_configured_route, test_p1_harness_isolation ×2).

## Review Focus

1. ABORT pressed in the 0.5 s between RFID and import at the end → no import, no CONVON, ABORTED (test in Task 1).
2. Broker down when the list finishes → ERROR, no CONVON, log says the tray was not returned and how many went out (Task 1).
3. Robot fails or is aborted mid-list → only the export was ever sent (Task 1, extend the existing loop test).
4. "Kho tự gửi lệnh" run completes → only CONVON, no warehouse command (Task 1).
5. A return command equal to a conveyor signal → refused before anything is sent (Task 1).

---

### Task 1: Fetch at start, return at the end

**Files:**
- Modify: `kr810_gui/processes/warehouse.py`, `kr810_gui/application/process_control.py`, `kr810_gui/processes/model.py`
- Test: `tests/test_warehouse.py`, `tests/test_process_offline.py`, `tests/test_processes.py` (titles, if asserted)

**Interfaces:**
- Produces: `Warehouse.fetch_messages(side, number) -> ((payload, "export"),)`;
  `Warehouse.return_messages(side, number) -> ((rfid, "RFID"), (imp, "import"))`. `Warehouse.messages` is removed.
- Produces: `RunPlan.messages` = fetch list (name kept), new field `RunPlan.returns: tuple` (after `messages`);
  `same_as` also compares `returns`. Both are `()` when the warehouse sends itself or in "Chạy ngay".
- Produces: `TITLES["send_code"] = "Gửi lệnh lấy khuôn, chờ cảm biến"`, `TITLES["run_belt"] = "Trả khuôn, cho băng tải chạy"`.

- [ ] **Step 1: Failing tests**
  - `test_warehouse.py`: `w.fetch_messages("R", 70) == (("0720GR700000", "export"),)`;
    `w.return_messages("R", 70) == (("0000GR700000", "RFID"), ("07100000GR70", "import"))`; old `messages` assertions removed.
  - `test_process_offline.py`:
    - `test_full_export`: `order == ["arm", (EXPORT_GR70, False, True), (RFID_GR70, False, True), (IMPORT_GR70, False, True), ("CONVON", False, True)]`.
    - `test_full_import`: before CONVOFF `sent("kho/lenh") == [EXPORT_GR70]`; after DONE `[EXPORT_GR70, RFID_GR70, IMPORT_GR70]` and `sent("MASTER") == ["CONVON"]`.
    - `test_import_sends_rfid_then_import` → `test_import_fetches_the_tray_with_export`: only `[EXPORT_GR70]`, still WAIT_CONVOFF.
    - `test_abort_between_messages_sends_no_import` → `test_abort_between_return_messages`: gap patched to 1.0 s, CONVOFF, wait for `[EXPORT, RFID]`, `request_abort()`; then no IMPORT, `sent("MASTER") == []`, state ABORTED.
    - `test_failed_second_publish_fails_the_flow` → `test_failed_return_publish_never_restarts_the_belt`: the import publish fails; state ERROR, `sent("MASTER") == []`, log contains "chưa trả khuôn về kho", run detail contains "1/2".
    - `test_failure_or_abort_never_restarts_the_belt`: add `sent("kho/lenh") == [EXPORT_GR70]` per sub-case (cleared between sub-cases by comparing a slice from the count before).
    - `test_warehouse_mode_waits_without_sending`: extend: CONVOFF → DONE → `sent("kho/lenh") == []`, `sent("MASTER") == ["CONVON"]`.
    - `test_prepare_refuses_…`: add a clash on the return list (`MqttFlowConfig("MASTER", "CONVOFF", "MASTER", IMPORT_GR70)` → "trùng tín hiệu băng tải").
    - `test_successful_send_names_the_cell`: after DONE the last step's detail is `"đã trả khuôn ô GR70"`.

- [ ] **Step 2: Run, expect FAIL** (`AttributeError: fetch_messages`, wrong order lists).

- [ ] **Step 3: Implement**
  - `warehouse.py`: the two methods; module docstring lists start/end.
  - `process_control.py`:
    - `prepare` builds `messages = fetch_messages(...)`, `returns = return_messages(...)`; the clash loop runs over both;
      `topic` set when either is non-empty; `import_trial_plan` passes `returns=()`.
    - New `_send_returns(plan) -> str` ("" = all sent, else reason). Same loop shape as `_send_messages`: gap before
      the 2nd, check `app._task_abort.is_set() or not app.mqtt_workflow.is_active()` before each publish (return
      `"aborted"`), publish with `retain=False`, log `MQTT gửi: … (RFID|import)`, mark the last step busy with
      `"trả khuôn ô GR70: đã gửi i/n"`; on a failed publish return `"chưa trả khuôn về kho: gửi lệnh thất bại (i/n đã gửi)"`.
    - `_run_task` success + not now: mark last busy `"trả khuôn ô GR70…"`, call `_send_returns`. "" → set DONE, then the
      existing `_task_completed` (CONVON); detail `"đã trả khuôn ô GR70"` when `plan.returns`. Aborted → state ABORTED,
      `app.cancel_mqtt_process("operator_abort")` if still active, mark last bad. Failed → state ERROR
      (step `QT_<last>_RUN_BELT`), `app._task_failed(plan.task_name, reason)`, mark last bad.
      The DONE state is set only after the returns went out.
    - Module docstring order line updated.
  - `model.py`: the two titles.

- [ ] **Step 4: Run the two test files, expect PASS; then the full suite: only the 3 baseline failures.**

### Task 2: Preview, confirmation, docs

**Files:**
- Modify: `kr810_gui/ui/run_panel.py`, `docs/MQTT_PROTOCOL.md`, `docs/EXPERIMENT_PLAN.md`, `docs/APP_OVERVIEW.md`
- Test: `tests/test_ui_process_panels.py`

**Interfaces:**
- Consumes: `Warehouse.fetch_messages/return_messages`, `RunPlan.messages/returns` from Task 1.

- [ ] **Step 1: Failing tests**
  - `test_cell_row_previews_the_exact_messages`: import and export both show
    `"Đầu: 0720GR700000 · Xong: 0000GR700000 → 07100000GR70"` (and the GL05 variant).
  - `test_confirmation_lists_the_commands_and_defaults_to_no`: text contains
    `"Bắt đầu: app gửi 0720GR700000 (lấy khuôn)."` and
    `"Xong việc: gửi 0000GR700000 (RFID) rồi 07100000GR70 (trả khuôn), rồi CONVON."` for both kinds.
    Warehouse mode keeps `"Xác nhận xong rồi kho MỚI gửi lệnh."`.

- [ ] **Step 2: Run, expect FAIL.**

- [ ] **Step 3: Implement** `_show_cell` and `_confirmation` with the exact text above.

- [ ] **Step 4: Docs**
  - `MQTT_PROTOCOL.md`: command table = start (both kinds: export) and end (both kinds: RFID, 0.5 s, import, then CONVON); abort/failure rules from the spec.
  - `EXPERIMENT_PLAN.md`: T10.7/T10.8 → both kinds send only the export at start; new T10.10 (full run: after HOME see
    RFID, import, CONVON in that order; the tray goes through the RFID reader into the same cell) and T10.11
    (DỪNG TÁC VỤ during the list → no RFID/import/CONVON).
  - `APP_OVERVIEW.md`: the process sentence.

- [ ] **Step 5: Run the UI test file, then the full suite: only the 3 baseline failures.**

### Task 3: Wider tool column, fitted comparison photo, less text (demo approved 2026-12-19)

Approved demo: `docs/superpowers/specs/2026-12-19-ui-trim-demo.html` (operator: "ok, 440 px").

**Files:**
- Modify: `kr810_gui/ui/main_window.py`, `kr810_gui/ui/kinematics_panel.py`, `kr810_gui/ui/process_editor.py` (comment),
  `kr810_gui/ui/calibration_check_panel.py`, `kr810_gui/ui/camera_pick_panel.py`, `kr810_gui/ui/combined_wizard_card.py`,
  `kr810_gui/ui/readiness_panel.py`, `kr810_gui/ui/history_panel.py`
- Test: `tests/test_ui_process_panels.py`, a new `tests/test_ui_trim.py`

**Interfaces:**
- Produces: `main_window.TOOL_COLUMN_PX = 440` used by both `setFixedWidth` calls; `kinematics_panel.TAB_WIDTH_PX` imports it.
- Produces: `calibration_check_panel.compare_image(calibration_photo, now_photo, rows, width) -> QImage | None`:
  whole frame, red = calibration, cyan = now (same tinting as today), outside `rows` darkened, the band boxed in
  `#facc15`, scaled to `width`. `strip_overlay` stays for callers/tests that use it.
- Produces: `FittedImage(QLabel)`: keeps the source QImage, rescales to its own width on resize, `heightForWidth` honours
  the aspect ratio (so the card grows instead of clipping).

- [ ] **Step 1: Failing tests**
  - Run-tab content fits: with the main window at 1366×768 offscreen (viewer `_init_vtk` stubbed), the Vận hành scroll
    content `minimumSizeHint().width() <= viewport().width()`; existing footer test bound becomes `TOOL_COLUMN_PX`.
  - `compare_image` of two 1280×720 images at width 400 → 400×225; a pixel outside the band is darker than the same
    pixel from `strip_overlay` of the whole frame; the band's top-left border pixel is yellow.
  - The comparison label after rendering an on-site result: pixmap width == label width, label height >= pixmap height.
  - Empty hint labels hidden: `CalibrationCheckPanel.message` and `CombinedWizardCard.message` are hidden when empty, shown with text.
  - Copy: no `"Giữ E-STOP"` in the readiness card or the stop caption (`"Không phải E-STOP."` stays); no subtitle label
    under the app title; camera chip shows `"Camera chưa chạy"` for a not-started worker and the reason line is hidden in
    that case; history off text `"Chưa bật ghi lịch sử."`; kinematics card title `"Bảng DH"` and no `"FK khớp"` text;
    background-history error `"Chưa so được ảnh nền: …"` (camera-not-running → `"camera chưa chạy"`);
    comparison text `"ĐẠT · lệch 0.12 mm · khớp 0.93 · 19/12 10:00 · đỏ cũ, xanh nay"`.

- [ ] **Step 2: Run, expect FAIL.**

- [ ] **Step 3: Implement** exactly the demo table; keep every tooltip and dialog text.

- [ ] **Step 4: Offscreen screenshots** of the Vận hành tab and the comparison card at 1366×768; compare with the demo.

- [ ] **Step 5: Run the UI test files, then the full suite: only the 3 baseline failures.**
