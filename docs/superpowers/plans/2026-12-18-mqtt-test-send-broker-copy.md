# MQTT test send, broker address, shorter copy — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Let the operator test the conveyor by publishing MQTT messages from the MQTT tab, change the broker address live, and (after a separate approval) shorten the GUI copy.

**Architecture:** Validation is pure (`mqtt/`), persistence is runtime data (`runtime/`), decisions live in `RobotApplication` (`application/core.py`) which both `RosNode` and `OfflineBackend` inherit; `ui/mqtt_panel.py` only collects text and calls `(ok, message)` methods. Busy gate = `self.processes.busy()`.

**Tech Stack:** Python 3.10, PySide6, paho-mqtt, unittest/pytest, offline backend (`python3 -m kr810_gui.offline`).

**Spec:** `docs/superpowers/specs/2026-12-18-mqtt-test-send-broker-copy-design.md`

## Global Constraints

- Run tests with `python3 -m pytest -q` from `kassow_robot_full_source/`; never run robot motion, never publish to the real broker during work (AGENTS.md).
- Test send: non-retained only; refused while `self.processes.busy()`; refused when not connected; topic/payload through `_validate_topic` / `_validate_payload` of `mqtt/flow_config.py` (payload ≤ 128).
- Broker: host = IPv4 or hostname (`[A-Za-z0-9.-]`, ≤ 253, no leading/trailing `.`/`-`), port 1–65535; file `~/.config/kr810_control/mqtt_broker.json` (env `KR810_MQTT_BROKER_CONFIG_PATH`), atomic write, missing/corrupt → env `KR810_MQTT_HOST/PORT`.
- Offline backend: broker not editable (`set_mqtt_broker` refused); test send goes to the loopback broker.
- UI copy in Vietnamese, short. Existing tests and the pre-existing failure `test_trigger_and_completion_use_the_configured_route` must not get worse.
- No git commits unless the operator asks (Commit steps below are skipped by default).
- Task 6 changes no text until the operator approves the old → new table.

## Review Focus

- Test send pressed during the start-up phase of a run (gripper opening, before the arm): must be refused — pinned in Task 3 (`_running` path via `processes.busy`).
- Host typed with spaces / `mqtt://` prefix / port as text: must be refused with a message, nothing saved — Task 1.
- "Kết nối" to an unreachable IP: app stays responsive, chip shows "Mất kết nối", address shown is the new one, retry is possible — Task 2 (connect_async, no blocking).
- Test send with the payload equal to the trigger (`MASTER = CONVOFF`) while idle: allowed, robot does not move (no armed run) — Task 3.
- Panel unlocks again after a run ends (lock follows `process_is_busy(status)` both ways) — Task 4.

---

### Task 1: Broker address validation + repository

**Files:**
- Create: `kr810_gui/mqtt/broker_config.py`, `kr810_gui/runtime/mqtt_broker_config.py`
- Modify: `kr810_gui/settings/runtime.py` (add `MQTT_BROKER_CONFIG_PATH`), `kr810_gui/offline/sandbox.py` (add `"KR810_MQTT_BROKER_CONFIG_PATH": "mqtt_broker.json"` to `SANDBOX_ENV`)
- Test: `tests/test_mqtt_broker_config.py`

**Interfaces:**
- Produces: `class MqttBrokerConfigError(ValueError)`; `validate_broker(host, port) -> tuple[str, int]` (strips host, accepts port as int or digit string); `class MqttBrokerRepository(path=None)` with `.load(default_host: str, default_port: int) -> tuple[str, int]`, `.save(host, port) -> tuple[str, int]` (validates first), `.last_error: str`. File JSON: `{"host": "...", "port": 1883}`.

- [ ] **Step 1: Write the failing tests**

```python
def test_valid_ipv4_and_hostname(self):
    self.assertEqual(validate_broker(" 10.60.227.155 ", "1883"), ("10.60.227.155", 1883))
    self.assertEqual(validate_broker("broker.lab", 8883), ("broker.lab", 8883))

def test_invalid_hosts_and_ports_are_rejected(self):
    for host, port in [("", 1883), ("10.60 .1.1", 1883), ("mqtt://10.0.0.1", 1883), ("-a.b", 1883),
                       ("a" * 254, 1883), ("10.0.0.1", 0), ("10.0.0.1", 65536), ("10.0.0.1", "abc")]:
        with self.assertRaises(MqttBrokerConfigError):
            validate_broker(host, port)

def test_missing_file_returns_defaults(self):      # tmp path
    self.assertEqual(repo.load("localhost", 1883), ("localhost", 1883)); self.assertEqual(repo.last_error, "")

def test_save_then_load_round_trip(self):
    repo.save("10.60.227.155", 1883); self.assertEqual(repo.load("x", 1), ("10.60.227.155", 1883))

def test_corrupt_file_falls_back_with_notice(self):   # write "{bad" / {"host": "", "port": 1}
    self.assertEqual(repo.load("localhost", 1883), ("localhost", 1883)); self.assertIn("using", repo.last_error)

def test_save_refuses_invalid_and_keeps_old_file(self):
    repo.save("10.0.0.1", 1883)
    with self.assertRaises(MqttBrokerConfigError): repo.save("bad host", 1883)
    self.assertEqual(repo.load("x", 1), ("10.0.0.1", 1883))
```

- [ ] **Step 2: Run** `python3 -m pytest -q tests/test_mqtt_broker_config.py` — Expected: FAIL (ImportError).
- [ ] **Step 3: Implement** both modules, modelled on `runtime/mqtt_flow_config.py` (tmp file + `replace`). Path constant mirrors `MQTT_FLOW_CONFIG_PATH` with default `~/.config/kr810_control/mqtt_broker.json`.
- [ ] **Step 4: Run** the same command plus `tests/test_offline_sandbox.py` — Expected: PASS.
- [ ] **Step 5: Commit** (only if asked).

### Task 2: Live reconnect + startup from the saved broker

**Files:**
- Modify: `kr810_gui/mqtt/transport.py`, `kr810_gui/application/core.py` (`_init_application`, `_init_mqtt`, `_status_dict`, new `set_mqtt_broker`), `kr810_gui/offline/backend.py`
- Test: `tests/test_mqtt_broker_config.py` (transport + core), `tests/test_offline_backend.py`

**Interfaces:**
- Consumes: Task 1 `validate_broker`, `MqttBrokerRepository`.
- Produces: `MqttTransport.reconfigure(host: str, port: int) -> bool` (stop, set `host`/`port`, `start()`; returns start result). `RobotApplication.set_mqtt_broker(host, port) -> tuple[bool, str]`. `_init_application(..., mqtt_broker_repository=None)`; attribute `self.mqtt_broker_repository`. Status keys `"mqtt_host": str`, `"mqtt_port": int` (from the transport).

- [ ] **Step 1: Write the failing tests**

```python
def test_reconfigure_restarts_client_on_new_address(self):
    clients = []
    t = MqttTransport(host="a", port=1, client_factory=lambda: clients.append(FakePahoClient()) or clients[-1])
    t.start(); self.assertTrue(t.reconfigure("10.60.227.155", 1883))
    self.assertTrue(clients[0].stopped)                     # loop_stop + disconnect called
    self.assertEqual(clients[1].connect_args, ("10.60.227.155", 1883, 60))
    self.assertEqual((t.host, t.port), ("10.60.227.155", 1883)); self.assertFalse(t.connected)

# core, on a minimal RobotApplication-like fake or source check where wiring is heavy:
def test_set_mqtt_broker_refused_while_busy_and_on_invalid_input(self): ...
    # busy -> (False, msg) and repository untouched; invalid -> (False, msg); ok -> saved + transport.reconfigure called

# tests/test_offline_backend.py
def test_broker_change_is_refused_offline(self):
    ok, message = self.backend.set_mqtt_broker("10.0.0.1", 1883)
    self.assertFalse(ok); self.assertTrue(self.backend.mqtt_connected)
    self.assertEqual(self.backend._status_dict()["mqtt_host"], "loopback")
```

`FakePahoClient` records `connect_async` args, `loop_start/loop_stop/disconnect` calls and accepts `on_*` attributes and `username_pw_set`.

- [ ] **Step 2: Run** `python3 -m pytest -q tests/test_mqtt_broker_config.py tests/test_offline_backend.py -k "broker or reconfigure"` — Expected: FAIL.
- [ ] **Step 3: Implement.** `set_mqtt_broker`: refuse when `self.processes.busy()` ("không đổi broker khi đang có quy trình"), validate, save (OSError → `(False, msg)`), `reconfigure`, set `self.mqtt_connected = False`, `self.mqtt = transport.client`, log `MQTT broker → host:port`, `_emit_status(force=True)`, return `(True, "host:port")`. Startup: in `_init_mqtt`, before `start()`, `host, port = self.mqtt_broker_repository.load(transport.host, transport.port)` and set them on the transport when it is an `MqttTransport` (has `reconfigure`); log `last_error` as a warning. `OfflineBackend.set_mqtt_broker` returns `(False, "chế độ offline dùng broker nội bộ")`; offline backend passes a sandbox repository so the real file is never read.
- [ ] **Step 4: Run** Step 2 command, then `python3 -m pytest -q tests/test_mqtt_* tests/test_offline_backend.py` — Expected: PASS except the one pre-existing failure.
- [ ] **Step 5: Commit** (only if asked).

### Task 3: Test send in the application core

**Files:**
- Modify: `kr810_gui/application/core.py` (new `mqtt_test_publish`)
- Test: `tests/test_offline_backend.py` (class `MqttTestSendTests(OfflineBackendTestCase)`)

**Interfaces:**
- Consumes: `_validate_topic(value, field)`, `_validate_payload(value, field)`, `MqttFlowConfigError` from `mqtt/flow_config.py`; existing `_mqtt_publish_topic(topic, payload, retain=False)`.
- Produces: `RobotApplication.mqtt_test_publish(topic, payload) -> tuple[bool, str]`; message on success `"topic = payload"`.

- [ ] **Step 1: Write the failing tests**

```python
def test_send_reaches_broker_non_retained_and_moves_conveyor(self):
    self.backend.cell.conveyor_running = False
    ok, _ = self.backend.mqtt_test_publish("MASTER", "CONVON")
    self.assertTrue(ok); self.assertIn(("kr810_app", b"CONVON"), self.master_messages())
    self.assertFalse(self.backend.broker.messages("MASTER")[-1][4])      # retain flag index per broker.messages tuple
    self.assertTrue(wait_until(lambda: self.backend.cell.conveyor_running, 2.0))

def test_trigger_payload_while_idle_does_not_move_robot(self):
    ok, _ = self.backend.mqtt_test_publish("MASTER", "CONVOFF"); time.sleep(0.3)
    self.assertTrue(ok); self.assertEqual(self.backend.robot.motion_log, [])

def test_refused_while_armed_and_during_startup(self):
    self.backend.set_app_enabled(True)
    self.assertTrue(self.backend.start_mqtt_pick_place_process("export", **demo_task_kwargs()))
    self.assertFalse(self.backend.mqtt_test_publish("MASTER", "CONVOFF")[0])
    self.assertEqual(self.state(), "MQTT_WAIT_CONVOFF"); self.assertEqual(self.backend.robot.motion_log, [])
    # start-up phase: patch self.backend.processes._running = True on an idle backend -> refused

def test_invalid_topic_payload_and_disconnected_are_refused(self):
    for topic, payload in [("", "X"), ("a/+", "X"), ("warehouse/robot/command", "abort"), ("MASTER", ""), ("MASTER", "x" * 129)]:
        self.assertFalse(self.backend.mqtt_test_publish(topic, payload)[0])
    self.backend.mqtt_connected = False
    self.assertFalse(self.backend.mqtt_test_publish("MASTER", "CONVON")[0])
```

Check the tuple layout of `LoopbackBroker.messages()` in `offline/robot_sim.py` before writing the retain assertion.

- [ ] **Step 2: Run** `python3 -m pytest -q tests/test_offline_backend.py -k MqttTestSend` — Expected: FAIL (AttributeError).
- [ ] **Step 3: Implement** `mqtt_test_publish`: busy → refuse; not `self.mqtt_connected` → refuse; validate (error text returned); `_mqtt_publish_topic(topic, payload, retain=False)`; log `MQTT test send: topic = payload → ok|failed`; return.
- [ ] **Step 4: Run** Step 2 command — Expected: PASS.
- [ ] **Step 5: Commit** (only if asked).

### Task 4: MQTT tab UI

**Files:**
- Modify: `kr810_gui/ui/mqtt_panel.py`
- Test: `tests/test_ui_mqtt_panel.py` (new; `PanelTestCase` pattern from `tests/test_ui_process_panels.py`, offline backend)

**Interfaces:**
- Consumes: `set_mqtt_broker`, `mqtt_test_publish`, status keys `mqtt_connected`, `mqtt_host`, `mqtt_port`, `process_is_busy(status)`.
- Produces widgets used by tests: `broker_host`, `broker_port` (QLineEdit), `connect_button`, `send_topic`, `send_payload` (QLineEdit), `send_button`, `quick_on_button`, `quick_off_button`, `send_history` (label, ≤ 5 lines newest first).

- [ ] **Step 1: Write the failing tests**

```python
def test_quick_buttons_fill_route_payloads(self):
    p.quick_on_button.click(); self.assertEqual((p.send_topic.text(), p.send_payload.text()), ("MASTER", "CONVON"))
    p.quick_off_button.click(); self.assertEqual(p.send_payload.text(), "CONVOFF")

def test_send_publishes_and_records_history(self):
    p.send_topic.setText("MASTER"); p.send_payload.setText("CONVON"); p.send_button.click()
    self.assertIn("MASTER = CONVON", p.send_history.text()); self.assertIn("✓", p.send_history.text())
    # 6 sends -> 5 lines

def test_send_and_connect_lock_while_busy_and_unlock_after(self):
    p.render_status(self.status(mqtt_flow_active=True))
    self.assertFalse(p.send_button.isEnabled()); self.assertFalse(p.connect_button.isEnabled())
    p.render_status(self.status()); self.assertTrue(p.send_button.isEnabled())

def test_broker_row_is_read_only_offline(self):
    self.assertTrue(p.broker_host.isReadOnly()); self.assertFalse(p.connect_button.isVisible() and p.connect_button.isEnabled())
```

- [ ] **Step 2: Run** `QT_QPA_PLATFORM=offscreen python3 -m pytest -q tests/test_ui_mqtt_panel.py` — Expected: FAIL.
- [ ] **Step 3: Implement.** Broker card: chip + host + port + "Kết nối" (real backend: confirm dialog "Kết nối tới host:port?"; offline: host shows "nội bộ (giả lập)", read-only, button hidden); `render_status` updates the shown address from status. New card "Gửi MQTT thử" under Broker: topic + payload + "Gửi", buttons labelled with the current route `done_payload` / `trigger_payload`; result line in the existing `Banner` style; no confirm dialog for sends (operator tests the belt repeatedly). Lock list in `render_status` gains the new widgets. Remove the "Đổi broker trong .env.local…" tooltip.
- [ ] **Step 4: Run** Step 2 command and `QT_QPA_PLATFORM=offscreen python3 -m pytest -q tests/test_ui_*` — Expected: PASS.
- [ ] **Step 5: Commit** (only if asked).

### Task 5: Docs + operator test

**Files:**
- Modify: `docs/MQTT_PROTOCOL.md` (section "Gửi thử / broker"), `docs/CONFIGURATION.md` (`mqtt_broker.json`, `KR810_MQTT_BROKER_CONFIG_PATH`, precedence over `.env.local`), `docs/EXPERIMENT_PLAN.md` (new T10.x: robot idle at HOME, send CONVON → belt runs; CONVOFF → belt stops; arm EXPORT → send controls disabled; change broker to a wrong IP → "Mất kết nối", back to 10.60.227.155 → "Đã kết nối"), `docs/APP_OVERVIEW.md` (MQTT tab row).

- [ ] **Step 1:** Write the sections. **Step 2:** `python3 -m pytest -q` — Expected: no new failures. **Step 3:** Commit (only if asked).

### Task 6: Shorter copy (two-stage, operator-gated)

**Files:**
- Create: `docs/superpowers/specs/2026-12-18-copy-trim-table.md`
- Modify after approval: the `kr810_gui/ui/*.py` and `kr810_gui/application/*.py` strings listed in the table; tests that assert on changed strings.

- [ ] **Step 1:** Collect every Vietnamese GUI string ≥ 35 characters (AST scan of `kr810_gui/`, excluding docstrings and `offline/`), group by tab, and write the table `file:line | cũ | mới | loại` where loại ∈ {bỏ, rút gọn, giữ (an toàn), giữ (lỗi)}; permanent card paragraphs → bỏ or tooltip ≤ 60 chars; confirmation dialogs → 1–2 lines; calibration-check method box → collapsed by default.
- [ ] **Step 2: STOP.** Send the table to the operator; change nothing until approved (edits allowed).
- [ ] **Step 3:** Apply the approved rows; run `grep` per old string to confirm it is gone; update tests asserting the old text.
- [ ] **Step 4:** `QT_QPA_PLATFORM=offscreen python3 -m pytest -q` — Expected: no new failures. Commit only if asked.
