# KR810 Control — Application Overview for Agents

> Purpose of this file: give any agent (or new engineer) a complete, accurate
> picture of this application in one read — what it does, how it is built,
> which rules are non-negotiable, and where to change things safely.
> Repository-level rules in `AGENTS.md` always take precedence.

---

## 1. Summary

| | |
|---|---|
| **What** | Operator GUI + process orchestration for a real **Kassow KR810** 7-axis cobot with an **OnRobot Quick Changer + 3FG25** gripper |
| **Job** | Bidirectional pick & place between two stations: **A → B (EXPORT)** and **B → A (IMPORT)** |
| **Start modes** | *Run now* (operator confirms) or *wait for an MQTT trigger* (default `MASTER = CONVOFF` from an ESP32 sensor), then publish a completion (default `MASTER = CONVON`) |
| **Platform** | Ubuntu 22.04, ROS 2 Humble, Python 3.10, PySide6 (Qt), VTK, paho-mqtt, Mosquitto (local), Kassow KORD C++ API |
| **Entry point** | `bash run_phase1.sh` (loads `.env.local`, sources ROS workspaces, runs `python3 main.py`) |
| **UI language** | Vietnamese labels; log/backend messages mostly English |

---

## 2. Safety rules (non-negotiable)

This software moves physical hardware. Agents must:

- **Never** execute robot motion, gripper actuation, MoveJoint/MoveLinear, or KORD commands while analysing/testing code.
- **Never** publish MQTT messages that could start a robot process or release an interlock (e.g. `CONVOFF`) against a live broker.
- **Never** change HOME, motion limits, safety tolerances, or weaken the gates below without explicit human approval.
- **Never** read, overwrite, migrate or delete the real taught-point file `~/.config/kr810_control/phase1_points.json`. Tests use temp files.
- **Never** run `main.py` / `run_phase1.sh` as a test on a machine connected to the robot.

Semantics that must be preserved:

- A ROS service response is **not** proof of arrival. A motion is complete only when the service responded **and** realtime feedback shows the target was physically reached (tolerance + stable samples).
- Automated MoveJoint requires **direct KORD** feedback to be live. ROS `/joint_states` is a display fallback only.
- **ĐIỀU KHIỂN / APP ENABLE** is a software command gate, not a safety-rated enable.
- **DỪNG TÁC VỤ / ABORT** blocks further task steps and stops jog; it is **not** an emergency stop and does not cancel motion already accepted by the controller.
- Gripper command completion does not prove an object was gripped.
- Every robot run needs explicit operator confirmation (dialog defaults to *No*).

Safe checks (no hardware, no network):

```bash
cd <repo>
QT_QPA_PLATFORM=offscreen python3 -m unittest discover -s tests
python3 -m compileall -q kr810_gui tests
```

---

## 3. Robot task contract

Four taught poses (runtime data, never source):

| Pose | Meaning |
|---|---|
| `A'` | approach pose directly above station A (MoveJoint target) |
| `A` | exact station A pose (reached only by MoveLinear from `A'`) |
| `B'` | approach pose directly above station B |
| `B` | exact station B pose |

A → B (EXPORT); B → A (IMPORT) is symmetrical:

```text
1  Current -> A'   MoveJoint
2  A' -> A         MoveLinear   -> GRIP   -> A -> A'  MoveLinear
3  A' -> B'        MoveJoint
4  B' -> B         MoveLinear   -> RELEASE -> B -> B' MoveLinear
5  B' -> HOME      MoveJoint
```

- **HOME** (degrees, set to the real cell by the owner): `[0, 0, 0, 90, 0, 90, 0]` in `kr810_gui/settings/motion.py`. Tests assert this exact value.
- Station/approach validation (`runtime/validation.py`): approach ≥ 10 mm above station, XY offset ≤ 8 mm, RPY difference ≤ 5°.
- Task stops at the first failed/aborted step, reports it, never retries or auto-recovers.
- Speeds: MoveJoint `TT_VEL` deg/s (1–30), MoveLinear `TT_VEL` mm/s (1–100). No synthetic durations.
- Gripper: digital output 1 = grip, 2 = release, 0.7 s pulse + 1.2 s settle (no physical feedback configured).
- Motion planning/MoveIt is intentionally postponed; MoveJoint transfer is not collision-checked.

---

## 4. Architecture

```text
GUI / Qt (kr810_gui/ui)
  │  Qt signals only (log, status, joint updates, completion, remote command)
  ▼
RosNode (kr810_gui/ros_node.py) — application + workflow coordinator
  ├── MQTT: flow_config (route) · protocol · validation · transport (Paho)
  ├── runtime: taught-point repository · MQTT route repository · geometry validation
  └── PickPlaceTask (tasks/pick_place.py)
        ├── MotionController (robot/motion.py)
        │     ├── ROS motion-service adapter (ros/services.py)
        │     └── KORD realtime adapter (kord/realtime.py → native C++ helper)
        └── GripperController (robot/gripper.py) → ROS digital output service
Realtime state ──► GUI status/joints ──► Visualization (VTK, read-only)
```

### Module map

| Path | Responsibility |
|---|---|
| `main.py`, `kr810_gui/main.py` | Start rclpy, MultiThreadedExecutor (4 threads) in a daemon thread, create `RosNode` + `RobotGUI`, run Qt loop, clean shutdown |
| `kr810_gui/ros_node.py` | `RosNode(Node)`: state subscriptions, KORD sample merge, status dict, APP/remote gates, jog, manual commands, Phase 1 task start/preflight, MQTT process state machine, MQTT route API, shutdown |
| `kr810_gui/tasks/pick_place.py` | Direction-independent route preparation/validation and step sequencing; emits `TaskEvent`s; returns `TaskResult` |
| `kr810_gui/robot/motion.py` | `move_joint`, `move_linear`, `move_linear_delta`: service call + physical arrival loop, watchdogs, abort handling |
| `kr810_gui/robot/gripper.py` | Digital-output pulse grip/release |
| `kr810_gui/kord/realtime.py` | Builds/starts `native/kord_joint_stream` (C++, read-only KORD heartbeat), parses `J,j1..j7[,master]` lines, liveness |
| `kr810_gui/ros/` | ROS request construction/clients, `SystemState` and `/joint_states` normalisation (no policy) |
| `kr810_gui/mqtt/flow_config.py` | `MqttFlowConfig` (trigger/done topic+payload) and safety validation |
| `kr810_gui/mqtt/transport.py` | Paho client lifecycle, subscriptions (incl. live re-subscribe), publish |
| `kr810_gui/mqtt/protocol.py`, `validation.py` | JSON interlock vocabulary/validation (**not wired** in current flow, see §6) |
| `kr810_gui/runtime/taught_points.py` | Taught-point JSON load/validate/update (atomic save) |
| `kr810_gui/runtime/mqtt_flow_config.py` | MQTT route JSON load (fallback to defaults) / save |
| `kr810_gui/settings/` | Source defaults per subsystem; env overrides (see §7). `config.py` re-exports all |
| `kr810_gui/ui/` | Qt presentation (see §5) |
| `kr810_gui/visualization/` | URDF/Xacro model loading, asset cache, VTK viewer (cannot make decisions) |
| `kr810_gui/application/remote_commands.py` | Decodes MQTT manual commands into `RosNode` calls |
| `kr810_gui/simulation/` | Offline peripheral simulator for the JSON interlock chain (currently incompatible with the app flow) |
| `firmware/esp32_sensor_raw/` | ESP32 sketch: GPIO13 sensor, debounce, publishes non-retained `MASTER/CONVOFF` once per new object |
| `models/kr810/` | Portable visualisation model (URDF + meshes) |
| `original_reference/` | Historical originals — do not modify |
| `tests/` | Pure unit/contract tests (no ROS graph, robot, broker) |

### Threading model

- Qt main thread: all widgets. Background threads talk to Qt **only via signals** on `RobotGUI`.
- ROS executor thread pool: subscriptions (`ReentrantCallbackGroup`s for state, motion, IO).
- Task worker thread: one Phase 1 cycle (`_task_thread`); manual commands use short-lived worker threads.
- KORD helper: subprocess + stdout/stderr reader threads.
- MQTT: Paho network loop thread; flow timeout monitor thread.

---

## 5. User interface (dark theme)

```text
┌ Header: KR810 Control · [Robot] [KORD] [MQTT] chips · [ĐIỀU KHIỂN: TẮT/BẬT] · [■ DỪNG TÁC VỤ] ┐
│ Status column          │  3D model (VTK) + camera toolbar  │  Tabs                           │
│ · Trạng thái quy trình │                                   │  Vận hành | Thủ công | MQTT     │
│ · Vị trí khớp J1–J7    │                                   │                                 │
│ · TCP X/Y/Z + details  │                                   │                                 │
└──────────────────────────────── Nhật ký (timestamped log, Xóa) ─────────────────────────────┘
```

| Tab | Content |
|---|---|
| **Vận hành** | ① taught-point badges A'/A/B'/B + "Dạy / chỉnh điểm" (opens teach dialog) · ② direction A→B (EXPORT) / B→A (IMPORT) · ③ start mode "Chạy ngay" / "Chờ tín hiệu MQTT" (shows active route + MQTT flow state) · speeds · one big start button (enabled only when ĐIỀU KHIỂN is on and nothing is running) · RESET |
| **Thủ công** | Về HOME, gripper open/close, hold-to-jog J1–J7, stop jog, TCP XYZ step (BASE) |
| **MQTT** | Broker connection, **trigger** topic/payload, **completion** topic/payload, "Áp dụng & lưu" (confirm dialog) / "Mặc định", allow remote commands |

UI files:

- `ui/theme.py` — colour tokens, global style sheet (applied to `QApplication`), helpers `card`, `button(variant)`, `chip`, `label`, `segmented`, `set_state(ok|warn|bad|busy|idle)`.
- `ui/main_window.py` — `RobotGUI`: layout, signals, model loading, persistence delegation, compatibility methods (`open_pick_place`, `open_inspection`, `start_pick_place`, …).
- `ui/status_panel.py` — status column and **`render_status(owner, status)`**, the only place backend status becomes widget state. `process_display()` maps process states to Vietnamese text + colour.
- `ui/process_controls.py` — `ProcessControls.build_panel()` and `start_pick_place()` (all start gates + confirmation).
- `ui/mqtt_panel.py` — `MqttPanel` (never publishes; calls `ros.set_mqtt_flow_config`).
- `ui/teach_controls.py` — `CustomMotionDialog` (capture/edit A, A', B, B'; persistence via parent).

GUI must not own MQTT protocol vocabulary or taught-point JSON (enforced by `tests/test_gui_architecture.py`).

---

## 6. MQTT

### Active flow (lab standard)

```text
Operator: Vận hành → ③ "Chờ tín hiệu MQTT" → KÍCH HOẠT EXPORT/IMPORT → confirm
  state WAIT_CONVOFF   (timeout KR810_MQTT_CONVOFF_TIMEOUT_SEC, default 120 s)
  ← <trigger_topic> = <trigger_payload>   (default MASTER = CONVOFF, must be non-retained)
  state ROBOT_TASK → preflight → PickPlaceTask (A→B or B→A)
  success → publish <done_topic> = <done_payload>  (default MASTER = CONVON, retain=false) → DONE
  fault/abort → nothing published → ERROR / ABORTED (operator must RESET)
```

### Operator-selectable route

- Stored in `~/.config/kr810_control/mqtt_flow.json` (`KR810_MQTT_FLOW_CONFIG_PATH`):
  `{"trigger_topic","trigger_payload","done_topic","done_payload"}`.
- Validation (`mqtt/flow_config.py`): exact topics (no `+`/`#`, no `$…`, no spaces), not under `warehouse/robot/…`, single-line payload ≤ 128 chars, and **completion ≠ trigger on the same topic** (would self-trigger).
- `RosNode.set_mqtt_flow_config(data)` → `(ok, message)`; refused while a flow is armed or a task runs; saves, re-subscribes the trigger topic live, logs, emits status. An armed process snapshots its route.
- Payload match is trimmed and case-insensitive.

### Other topics

| Topic | Use |
|---|---|
| `warehouse/robot/command` | manual/legacy commands (`status`, `abort` always; others need "Cho phép lệnh qua MQTT") |
| `warehouse/robot/status` | retained status dict (published ≈ every 0.2 s) |
| `warehouse/robot/completed`, `/fault` | manual task results |

### Not wired

The JSON interlock chain (`export_start → export_ready → item_at_station → conveyor_stopped → robot_done → export_done`) in `mqtt/protocol.py`, `mqtt/validation.py` and `simulation/` is not used by the current app. Don't run the peripheral simulator live alongside the app.

---

## 7. Configuration and runtime data

Precedence: `.env.local` → process env → `kr810_gui/settings/` defaults. `.env.local` is git-ignored and may hold credentials; never commit or print it.

| Variable | Default |
|---|---|
| `KR810_MQTT_HOST` / `_PORT` | `localhost` / `1883` |
| `KR810_MQTT_USERNAME` / `_PASSWORD` | empty |
| `KR810_MQTT_PREFIX` | `warehouse/robot` |
| `KR810_MQTT_MASTER_TOPIC` | `MASTER` (default trigger/completion topic) |
| `KR810_MQTT_CONVOFF_TIMEOUT_SEC` | `120` |
| `KR810_MQTT_QOS` | `1` |
| `KR810_KORD_ROBOT_IP` / `_PORT` / `_SESSION_ID` | `192.168.38.1` / `7582` / `1` |
| `KR810_PHASE1_POINTS_PATH` | `~/.config/kr810_control/phase1_points.json` |
| `KR810_MQTT_FLOW_CONFIG_PATH` | `~/.config/kr810_control/mqtt_flow.json` |
| `KR810_ROBOT_DESCRIPTION`, `KR810_MODEL_PATH` | empty (auto-discovery) |

Source-controlled behaviour defaults (not env): HOME, motion limits/tolerances, gripper outputs/timing, ROS interface names (`/kr/system/state`, `/joint_states`, `/kr/motion/jog_joint`, `/kr/motion/move_joint`, `/kr/motion/move_linear`, `/kr/iob/set_digital_output`), UI rates.

---

## 8. RosNode API used by the UI

| Method | Notes |
|---|---|
| `set_app_enabled(bool)` | disabling also stops jog and requests abort |
| `set_remote_enabled(bool)` | gate for MQTT manual commands |
| `request_abort()` / `reset_task()` | reset refused while motion/gripper/task active |
| `home(speed)`, `move_point(joints, speed, name)` | manual MoveJoint; rejected while a task thread is alive (abort is never cleared by manual commands) |
| `cartesian_step(dx, dy, dz, speed)`, `move_linear_pose(...)` | manual MoveLinear |
| `gripper_open()`, `gripper_close()` | manual pulse |
| `jog_joint(index, velocity)`, `stop_jog()` | 100 Hz jog publication until stop |
| `run_phase1_pick_place(..., direction)` | robot-only cycle (preflight: state, KORD, services) |
| `start_mqtt_pick_place_process(process, ...)` | arm EXPORT/IMPORT and wait for trigger |
| `get_mqtt_flow_config()` / `set_mqtt_flow_config(data)` | route API (§6) |
| `get_current_joint()`, `get_current_tcp_pose()`, `has_fresh_state()`, `kord_feedback_live()` | state reads |

Status dict keys (emitted via `status_signal` and MQTT status): `robot_connected, ros, robot_state, robot_mode, motion_busy, gripper_busy, app_enabled, remote_enabled, mqtt_connected, mqtt_flow_active, mqtt_flow_process, mqtt_flow_state, mqtt_flow_job_id, mqtt_flow_last_event, mqtt_route, joint_source, system_state_age, joint_feedback_age, tcp_pos, tcp_rot, master_speed_pct, kord_live, process_state, process_step, process_error, process_elapsed_sec`.

Process states: `IDLE, STARTING, MQTT_WAIT_CONVOFF, MQTT_ROBOT_TASK, STEP_1_… … STEP_5_HOME, DONE, ERROR, ABORTED, ABORT_REQUESTED`.

---

## 9. Tests

All tests are pure and safe. Key suites:

| File | Covers |
|---|---|
| `test_robot_contract.py`, `test_settings.py` | HOME exact value, hybrid sequence, defaults |
| `test_pick_place_task.py` | step order both directions, stop on first failure |
| `test_robot_controllers.py`, `test_kord_realtime.py` | arrival logic, KORD parsing/liveness |
| `test_manual_command_abort.py` | manual commands cannot clear a running task's abort |
| `test_mqtt_flow_config.py` | route validation, persistence, live re-subscribe, RosNode wiring |
| `test_mqtt_*`, `test_peripheral_simulator.py`, `test_esp32_firmware_contract.py` | transport, protocol, simulator, firmware contract |
| `test_gui_architecture.py`, `test_visualization_architecture.py` | UI boundaries, start gates, confirmation default No, operation panel behaviour |
| `test_taught_points.py`, `test_ros_adapters.py` | runtime data and ROS adapters |

---

## 10. Known open issues (as of this revision)

| Sev | Where | Issue |
|---|---|---|
| P1 | `robot/motion.py` `move_joint` | KORD liveness checked only before sending; if KORD drops mid-move, arrival can be confirmed from ROS fallback joints |
| P1 | `ros_node.py` jog | no dead-man timeout: if a button release is missed, jog continues until "Dừng jog" |
| P1 | MQTT trigger | plain-text trigger has no job ID/timestamp; any client on the trigger topic can start an armed task → use broker auth/ACL |
| P2 | `mqtt/protocol.py`, `validation.py`, `simulation/` | JSON interlock chain is dead code / simulator incompatible with current flow |
| P2 | `ros_node.py` `_emit_status` | retained status published up to 5 Hz |
| P2 | `scripts/check_project.sh` | compiles only top-level package files |

---

## 11. How to work on this repo (for agents)

1. Read `AGENTS.md`, this file, and the contract tests for the area you touch.
2. Explain root cause → name exact files/functions → smallest patch.
3. Keep subsystem boundaries (GUI never owns MQTT vocabulary or taught-point JSON; visualization never decides).
4. Run the pure test suite + compileall; show the diff.
5. Do not run anything that moves the robot or publishes process MQTT; ask for an explicit physical test plan.
6. Bug reports: severity P0/P1/P2, file, class/function, root cause, impact, proposed fix.

Glossary: **KORD** — Kassow realtime API (direct joint feedback); **TP** — Teach Pendant; **TCP** — tool centre point; **TT_VEL** — Kassow velocity-based motion target type; **EXPORT/IMPORT** — A→B / B→A process; **CONVOFF/CONVON** — default conveyor stop/resume payloads.
