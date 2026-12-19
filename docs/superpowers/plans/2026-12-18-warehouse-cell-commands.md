# Warehouse Cell Commands Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the hand-typed item-code table with a cell picker. The app builds the warehouse's 12-character commands, and IMPORT sends an RFID command first.

**Architecture:** A new pure module `processes/warehouse.py` holds the settings (station letter and number, topic, wait, mode, last cell) and the message builders. `ProcessControl` freezes the generated messages into `RunPlan` and publishes them in order after arming. A new MQTT-tab card replaces `CodesPanel`, and the run tab's "Mã hàng" row becomes "Ô kho" with a live preview.

**Tech Stack:** Python 3, PySide6, paho-mqtt (through the existing transport), unittest/pytest with `QT_QPA_PLATFORM=offscreen`.

**Spec:** `docs/superpowers/specs/2026-12-18-warehouse-cell-commands-design.md` (demo: `2026-12-18-warehouse-cell-demo.html`)

## Global Constraints

- Commands, exactly: RFID `0000`+cell+`0000`; export `0`+station+`2`+`0`+cell+`0000`; import `0`+station+`1`+`0`+`0000`+cell. Cell = letter + `L`/`R` + 2-digit number (1–99).
- Defaults: station letter `G`, station number `7`, wait 180 s. Gap between RFID and import: 0.5 s (`WAREHOUSE_MESSAGE_GAP_SEC`).
- Station letter: one ASCII letter A–Z, stored uppercase. Station number: int 1–9 (bool refused).
- UI copy is Vietnamese. Validator messages shown in the UI are Vietnamese.
- No git commits unless the operator asks (this plan has no commit steps). Branch `feature/roadmap-phases`.
- Never run robot motion or the camera, and never publish to the real broker. Tests use the offline backend and its loopback broker only.
- Test command base: `QT_QPA_PLATFORM=offscreen python3 -m pytest -q -p no:cacheprovider`.

## Review Focus

1. ABORT/RESET/DỪNG TÁC VỤ during the 0.5 s gap must leave the import unsent. Pinned in Task 2 (`test_abort_between_messages_sends_no_import`).
2. If the station or topic changes between the confirmation dialog and the start, the start must refuse rather than send other commands. Pinned in Task 2 (`test_station_change_after_confirm_refuses`).
3. A hand-edited or damaged `warehouse.json` (letter `đ`, station `"7"`, last number 0, not JSON) must give a clear refusal or a fallback, never a crash at startup. Pinned in Task 1.
4. If the broker drops after the RFID message, the import publish fails: the flow fails, it is logged, and nothing is retried. Pinned in Task 2 (`test_failed_second_publish_fails_the_flow`).
5. A legacy `process_codes.json` (with swapped codes) must migrate only mode, topic and wait, and leave the old file on disk. Pinned in Task 1.

---

### Task 1: Warehouse settings and message builders

**Files:**
- Create: `kr810_gui/processes/warehouse.py`
- Modify: `kr810_gui/settings/process.py` (constants)
- Test: `tests/test_warehouse.py`

**Interfaces:**
- Produces:
  - `MODE_APP = "app"`, `MODE_WAREHOUSE = "warehouse"`, `SIDES = ("L", "R")`.
  - `cell_name(letter: str, side: str, number: int) -> str`, which raises `ValueError` for a side outside `SIDES`, a number outside 1–99, or a bool number.
  - `@dataclass(frozen=True) Warehouse` with fields `mode="app"`, `topic=""`, `wait_sec=SENSOR_WAIT_DEFAULT_SEC`, `station_letter="G"`, `station_number=7`, `last_side="R"`, `last_number=1`. Methods:
    - `.to_dict()`
    - `.cell(side, number) -> str`
    - `.messages(kind, side, number) -> tuple[tuple[str, str], ...]`, as `(payload, label)` pairs with label in `"export"`, `"RFID"`, `"import"`; `()` for any other kind.
  - `validate_warehouse(data: dict, flow_config) -> Warehouse`, which raises `DataFileError`.
  - `WarehouseRepository(path, legacy_path=None)` with:
    - `.load(flow_config) -> Warehouse`
    - `.save(data, flow_config) -> Warehouse`
    - `.remember_cell(warehouse, side, number) -> Warehouse`
  - Settings: `WAREHOUSE_STATION_LETTER_DEFAULT = "G"`, `WAREHOUSE_STATION_NUMBER_DEFAULT = 7`, `WAREHOUSE_CELL_NUMBERS = (1, 99)`, `WAREHOUSE_MESSAGE_GAP_SEC = 0.5`.

- [ ] **Step 1: Write the failing tests** in `tests/test_warehouse.py` (use `ROUTE` and `DataFileError` as `tests/test_processes.py` does):

```python
def test_messages_match_the_warehouse_examples(self):
    w = Warehouse(station_letter="G", station_number=7)
    self.assertEqual(w.messages("export", "R", 70), (("0720GR700000", "export"),))
    self.assertEqual(w.messages("import", "R", 70), (("0000GR700000", "RFID"), ("07100000GR70", "import")))
    self.assertEqual(w.messages("normal", "R", 70), ())

def test_cell_number_is_two_digits_and_checked(self):
    self.assertEqual(cell_name("G", "L", 5), "GL05")
    for side, number in (("R", 0), ("R", 100), ("X", 5), ("R", True), ("r", 5)):
        with self.subTest(side=side, number=number), self.assertRaises(ValueError):
            cell_name("G", side, number)

def test_validate_normalizes_the_letter(self):
    w = validate_warehouse({"station_letter": "g", "station_number": 3, "topic": "MASTER"}, ROUTE)
    self.assertEqual((w.station_letter, w.station_number, w.topic), ("G", 3, "MASTER"))
    self.assertEqual(validate_warehouse({}, ROUTE), Warehouse())

def test_validate_refuses_bad_settings(self):
    for changes in ({"station_letter": ""}, {"station_letter": "GG"}, {"station_letter": "1"},
                    {"station_letter": "Đ"}, {"station_number": 0}, {"station_number": 10},
                    {"station_number": True}, {"station_number": "7"}, {"topic": "kho/#"},
                    {"wait_sec": 29}, {"wait_sec": 601}, {"wait_sec": float("nan")}, {"mode": "x"}):
        with self.subTest(changes=changes), self.assertRaises(DataFileError):
            validate_warehouse(changes, ROUTE)

def test_bad_last_cell_falls_back_to_default(self):
    w = validate_warehouse({"last_side": "Q", "last_number": 0}, ROUTE)
    self.assertEqual((w.last_side, w.last_number), ("R", 1))

def test_repository_migrates_only_mode_topic_wait_from_legacy_codes(self):
    # legacy file: {"mode": "app", "topic": "MASTER", "wait_sec": 120, "codes": [{"code": "71", ...}]}
    w = repo.load(ROUTE)
    self.assertEqual((w.mode, w.topic, w.wait_sec, w.station_letter, w.station_number),
                     ("app", "MASTER", 120.0, "G", 7))
    self.assertTrue(legacy.exists())       # untouched
    self.assertFalse(path.exists())        # nothing written until Lưu

def test_save_refuses_empty_topic_in_app_mode(self):
    with self.assertRaises(DataFileError):
        repo.save({"mode": "app", "topic": ""}, ROUTE)
    self.assertEqual(repo.save({"mode": "warehouse", "topic": ""}, ROUTE).mode, "warehouse")

def test_remember_cell_persists(self):
    w = repo.save({"topic": "MASTER"}, ROUTE)
    repo.remember_cell(w, "L", 5)
    self.assertEqual((repo.load(ROUTE).last_side, repo.load(ROUTE).last_number), ("L", 5))

def test_damaged_file_raises_data_file_error(self):
    path.write_text("{not json")
    with self.assertRaises(DataFileError):
        repo.load(ROUTE)
```

- [ ] **Step 2: Run to verify they fail**
  Run: `QT_QPA_PLATFORM=offscreen python3 -m pytest -q -p no:cacheprovider tests/test_warehouse.py`
  Expected: collection error, `ModuleNotFoundError: kr810_gui.processes.warehouse`.

- [ ] **Step 3: Implement `kr810_gui/processes/warehouse.py` and the settings constants**
  - Reuse `read_json`/`write_json`/`DataFileError` from `processes/files.py`, `_validate_topic` from `mqtt/flow_config.py`, and the `_vietnamese` wording from `processes/codes.py` (move it here).
  - The topic is validated only when non-empty. `save` adds the empty-topic refusal for app mode: "Topic gửi lệnh không được để trống".
  - Letter check: `len == 1 and "A" <= upper <= "Z"`.
  - The legacy migration reads `legacy_path` only when `path` is missing, and keeps `mode`, `topic` and `wait_sec` when they validate.

- [ ] **Step 4: Run to verify they pass**
  Run: same command. Expected: all pass.

---

### Task 2: Process control sends the generated commands

**Files:**
- Modify: `kr810_gui/application/process_control.py`, `kr810_gui/application/core.py` (lines ~329 and ~2717: `load_codes` → `load_warehouse`), `kr810_gui/processes/model.py` (`TITLES["send_code"] = "Gửi lệnh kho, chờ cảm biến"`)
- Test: `tests/test_process_offline.py`, `tests/test_processes.py` (remove `CodeTests` and the `codes` import)

**Interfaces:**
- Consumes: Task 1 `Warehouse`, `WarehouseRepository`, `validate_warehouse`, `MODE_APP`, `WAREHOUSE_MESSAGE_GAP_SEC`.
- Produces:
  - `RunPlan` with `cell: tuple` (`(side, number)` or `()`), `cell_name: str`, `messages: tuple` (pairs from `Warehouse.messages`) and `topic: str`. The `code` and `payload` fields are removed. `same_as` compares `messages` and `topic`.
  - `ProcessControl` attributes `warehouse` and `warehouse_error`, and methods:
    - `load_warehouse()`
    - `save_warehouse(data) -> (ok, reason)`
    - `prepare(name, *, now, cell=None, speeds=None)`
  - The repository is built as `WarehouseRepository(directory / "warehouse.json", legacy_path=directory / "process_codes.json")`.
  - `start(plan)` saves `plan.cell` as the last cell after a non-`now` start is accepted.
  - The run status key `"code"` and the history `code=` now carry `plan.cell_name`.

- [ ] **Step 1: Write the failing tests** in `tests/test_process_offline.py`.
  - Replace `CODES` with `WAREHOUSE = {"mode": "app", "topic": "kho/lenh", "wait_sec": 180, "station_letter": "G", "station_number": 7}` and `save_codes` with `save_warehouse`.
  - Change the helpers so they pass `cell=("R", 70)` where they passed `code="A01"`.
  - New tests:

```python
def test_export_sends_the_export_command(self):          # after CONVOFF wait is armed
    self.start("Xuất hàng", cell=("R", 70)); self.wait_state("MQTT_WAIT_CONVOFF")
    self.assertEqual(self.sent("kho/lenh"), ["0720GR700000"])

def test_import_sends_rfid_then_import(self):
    self.start("Nhập hàng", cell=("R", 70)); self.wait_state("MQTT_WAIT_CONVOFF")
    self.assertTrue(wait_until(lambda: len(self.sent("kho/lenh")) == 2, 5))
    self.assertEqual(self.sent("kho/lenh"), ["0000GR700000", "07100000GR70"])
    self.assertIn("(RFID)", self.gui.text())

def test_abort_between_messages_sends_no_import(self):   # patch WAREHOUSE_MESSAGE_GAP_SEC in process_control to 1.0
    self.start("Nhập hàng", cell=("R", 70))
    self.assertTrue(wait_until(lambda: self.sent("kho/lenh") == ["0000GR700000"], 5))
    self.backend.abort_task(); time.sleep(1.3)
    self.assertEqual(self.sent("kho/lenh"), ["0000GR700000"])

def test_failed_second_publish_fails_the_flow(self):     # wrap _mqtt_publish_topic: 1st True, 2nd False
    ...; self.wait_state("ERROR", "FAILED")              # whichever terminal state _mqtt_fail_flow sets today
    self.assertEqual(calls, ["0000GR700000", "07100000GR70"])   # attempted once each, no retry
    self.assertIn("gửi lệnh kho thất bại", self.gui.text())

def test_station_change_after_confirm_refuses(self):
    plan = self.plan("Xuất hàng", cell=("R", 70))
    self.backend.processes.save_warehouse({**WAREHOUSE, "station_number": 8})
    ok, reason = self.backend.processes.start(plan)
    self.assertFalse(ok); self.assertIn("vừa thay đổi", reason); self.assertEqual(self.sent("kho/lenh"), [])

def test_start_remembers_the_cell(self):
    self.start("Xuất hàng", cell=("L", 5))
    w = self.backend.processes.warehouse
    self.assertEqual((w.last_side, w.last_number), ("L", 5))

def test_prepare_refuses_missing_topic_missing_cell_and_signal_clash(self):
    # topic "" (warehouse.json written by hand) → "chưa nhập Topic gửi lệnh"; cell=None → "chưa chọn ô kho";
    # route trigger payload equal to a generated message on the same topic → refused
```

  Adapt `test_warehouse_mode…`-style tests (`save_warehouse({**WAREHOUSE, "mode": "warehouse"})`, `start(cell=None)`) so that nothing is sent on `kho/lenh`.

- [ ] **Step 2: Run to verify they fail**
  Run: `QT_QPA_PLATFORM=offscreen python3 -m pytest -q -p no:cacheprovider tests/test_process_offline.py`
  Expected: failures and errors on `save_warehouse` and the `cell=` keyword.

- [ ] **Step 3: Implement in `process_control.py`**
  - `prepare`, for a non-`now` run in app mode, refuses in this order:
    1. `warehouse_error`
    2. empty topic: "chưa nhập Topic gửi lệnh (tab MQTT → Kho)"
    3. `cell` is None: "chưa chọn ô kho"
    4. `ValueError`: "ô kho không hợp lệ"
    5. any generated payload equal (`normalize_payload`) to the route trigger or done payload on the same topic.
  - `_open_and_arm` replaces the single publish with a loop over `plan.messages`:
    - before every message after the first, `time.sleep(WAREHOUSE_MESSAGE_GAP_SEC)`;
    - then, if `app._abort_epoch is not epoch` or the workflow is no longer armed, log "không gửi tiếp lệnh kho (đã dừng)" and return;
    - publish with `retain=False`, then log `MQTT gửi: {topic} -> {payload} ({label})`;
    - on failure, log "✗ gửi lệnh kho thất bại", call `app._mqtt_fail_flow("gửi lệnh kho thất bại")` and return.
  - The step detail is `đã gửi lệnh ô {cell_name}` in app mode, otherwise "chờ kho gửi lệnh".
  - Update the drop-trial `RunPlan(...)` (~line 481) to the new fields.

- [ ] **Step 4: Run to verify they pass**
  Run: `QT_QPA_PLATFORM=offscreen python3 -m pytest -q -p no:cacheprovider tests/test_process_offline.py tests/test_processes.py tests/test_warehouse.py`
  Expected: all pass.

---

### Task 3: MQTT-tab card "Kho" and the run tab's cell picker

**Files:**
- Create: `kr810_gui/ui/warehouse_panel.py`
- Delete: `kr810_gui/ui/codes_panel.py`, `kr810_gui/processes/codes.py`
- Modify: `kr810_gui/ui/run_panel.py`, `kr810_gui/ui/mqtt_panel.py`, `kr810_gui/ui/main_window.py`
- Test: `tests/test_ui_process_panels.py`, `tests/test_gui_architecture.py` (module list: `codes_panel` → `warehouse_panel`)

**Interfaces:**
- Consumes: Task 2 `ProcessControl.warehouse`, `warehouse_error`, `save_warehouse`, `prepare(cell=)`, `RunPlan.cell_name`, `RunPlan.messages`.
- Produces:
  - `WarehousePanel(ros, parent=None, on_saved=None)` with widgets `mode_buttons`, `letter` (QLineEdit, max length 1), `station` (QSpinBox 1–9), `topic`, `wait`, `save_button` and `message`, and methods `values() -> dict`, `save()`, `fill()`, `set_locked(bool)`.
  - `MqttPanel(..., on_warehouse_saved=None)` with attribute `warehouse_panel`.
  - `RunPanel(..., open_warehouse=None)` with:
    - widgets `side_buttons` (`"L"` → "Trái", `"R"` → "Phải"), `cell_number` (QSpinBox 1–99), `cell_name`, `messages_label` and `station_button` ("Sửa trạm");
    - `cell_choice() -> (side, number)`.

- [ ] **Step 1: Write the failing tests** in `tests/test_ui_process_panels.py`. Replace the CodesPanel tests and the code-box assertions:

```python
def test_warehouse_panel_saves_and_uppercases_the_letter(self):
    panel = WarehousePanel(self.backend)
    panel.letter.setText("g"); panel.station.setValue(7); panel.topic.setText("kho/lenh"); panel.save()
    self.assertEqual(self.backend.processes.warehouse.station_letter, "G")
    self.assertIn("Đã lưu", panel.message.text())

def test_warehouse_panel_shows_why_it_did_not_save(self):
    panel.letter.setText("1"); panel.save()
    self.assertIn("Chưa lưu", panel.message.text())

def test_cell_row_shows_only_for_export_import_in_app_mode(self):
    # visible for XUẤT/NHẬP with mode app; hidden for KHÁC; hidden after saving mode "warehouse"

def test_cell_row_previews_the_exact_messages(self):
    run.kind_buttons["import"].click(); run.side_buttons["R"].click(); run.cell_number.setValue(70)
    self.assertEqual(run.cell_name.text(), "GR70")
    self.assertIn("0000GR700000 → 07100000GR70", run.messages_label.text())
    self.assertIn("ô GR70", run.start_button.text())

def test_cell_picker_opens_on_the_last_cell(self):
    # save_warehouse + remember L/5 before building RunPanel → side L checked, number 5

def test_confirmation_lists_the_commands(self):          # replaces test_confirmation_names_code_and_slot…
    # import → title contains "ô GR70", text contains "0000GR700000 (RFID) rồi 07100000GR70", default No
    # export → text contains "App gửi 0720GR700000."
```

- [ ] **Step 2: Run to verify they fail**
  Run: `QT_QPA_PLATFORM=offscreen python3 -m pytest -q -p no:cacheprovider tests/test_ui_process_panels.py tests/test_gui_architecture.py`
  Expected: `ImportError` for `warehouse_panel`.

- [ ] **Step 3: Implement**
  - Move `MODE_APP`/`MODE_WAREHOUSE` imports to `processes/warehouse.py` and delete the two old modules.
  - The run panel's plan key includes `cell_choice()`.
  - `messages_label` shows `Gửi: ` + payloads joined with ` → `, or `warehouse_error`.
  - The hint for the old "Chưa có mã hàng" case goes away.
  - Confirmation copy follows the spec ("App gửi … (RFID) rồi …." / "App gửi …." / "Xác nhận xong rồi kho MỚI gửi lệnh.").
  - `main_window` passes `open_warehouse` and `on_warehouse_saved=self.run_panel.refresh_lists`.

- [ ] **Step 4: Run to verify they pass**
  Run: `QT_QPA_PLATFORM=offscreen python3 -m pytest -q -p no:cacheprovider tests/test_ui_*.py tests/test_gui_architecture.py`
  Expected: all pass.

---

### Task 4: Docs and full suite

**Files:**
- Modify: `docs/MQTT_PROTOCOL.md` (replace the "Item codes" paragraph with the command table and the RFID-then-import order and gap), `docs/CONFIGURATION.md` (`KR810_PROCESS_DIR`: `warehouse.json`; `process_codes.json` is read once for migration), `docs/APP_OVERVIEW.md` (MQTT tab "Kho", run tab "Ô kho"), `docs/EXPERIMENT_PLAN.md` (T8.3 wording plus new T10.6–T10.9)

- [ ] **Step 1: Write the docs.** T10.6–T10.9 are operator tests:
  - T10.6: check that the card loads with G/7/MASTER.
  - T10.7: XUẤT ô GR70 with no belt running; `mosquitto_sub -t MASTER -v` shows `0720GR700000`; DỪNG TÁC VỤ.
  - T10.8: NHẬP ô GR70 shows `0000GR700000` then `07100000GR70` about 0.5 s apart.
  - T10.9: the warehouse side confirms that it received and processed both messages.

- [ ] **Step 2: Run the full suite**
  Run: `QT_QPA_PLATFORM=offscreen timeout 900 python3 -m pytest -q -p no:cacheprovider`
  Expected: only the 4 failures from before this plan (`test_trigger_and_completion_use_the_configured_route`, `test_s5_cartesian_jog_deadman_stops_without_keepalive` (flaky), and the two `test_p1_harness_isolation` tests); everything else passes.

- [ ] **Step 3:** `grep -rn "codes_panel\|processes.codes\|save_codes\|load_codes" kr810_gui tests docs`
  Expected: no hits outside `docs/superpowers/` history.
