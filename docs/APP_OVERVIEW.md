# KR810 Control — Application Overview for Agents

> Purpose: give any agent (or new engineer) a complete, accurate picture of
> this application in one read — what it does, how it is built, which rules
> are non-negotiable, and where to change things safely.
> Repository rules in `AGENTS.md` always take precedence.
> Revision: roadmap phases 0–4 (2026-10-31, branch `feature/roadmap-phases`).

---

## 1. Summary

| | |
|---|---|
| **What** | Operator GUI + process orchestration for a real **Kassow KR810** 7-axis cobot with **OnRobot Quick Changer + 3FG25** gripper |
| **Job** | Bidirectional pick & place between two stations: **A → B (EXPORT)** and **B → A (IMPORT)** |
| **Start modes** | *Run now* (operator confirms) or *wait for an MQTT trigger* (default `MASTER = CONVOFF` from an ESP32 sensor), then publish a completion (default `MASTER = CONVON`) |
| **Platform** | Ubuntu 22.04, ROS 2 Humble, Python 3.10, PySide6, VTK, paho-mqtt, Mosquitto (local), Kassow KORD C++ API |
| **Entry points** | real robot: `bash run_phase1.sh` · offline simulation: `python3 -m kr810_gui.offline` |
| **Thesis tooling** | per-cycle telemetry (JSONL) + `scripts/analyze_telemetry.py` (cycle time, ISO 9283 AP/RP, latency, reliability) |
| **UI language** | Vietnamese labels; log/backend messages mostly English |

---

## 2. Safety rules (non-negotiable)

This software moves physical hardware. Agents must:

- **Never** execute robot motion, gripper actuation, MoveJoint/MoveLinear, or KORD commands while analysing/testing code.
- **Never** publish MQTT messages that could start a robot process or release an interlock (e.g. `CONVOFF`) against a live broker.
- **Never** change HOME, motion limits, safety tolerances or the phase-1 gate constants, or weaken any gate, without explicit human approval.
- **Never** read, overwrite, migrate or delete the real taught-point file `~/.config/kr810_control/phase1_points.json`. Tests use temp files; the offline backend uses a sandbox.
- **Never** run `main.py` / `run_phase1.sh` as a test on a machine connected to the robot. Use the offline backend instead.
- **Never** present offline-simulation results as robot measurements.

Semantics that must be preserved:

- A ROS service response is **not** proof of arrival. A motion is complete only when the service responded **and** realtime feedback shows the target was physically reached (tolerance + stable samples).
- Automated MoveJoint requires **direct KORD** feedback, live during the whole arrival wait (phase-1 gate). ROS `/joint_states` is a display fallback only.
- **ĐIỀU KHIỂN / APP ENABLE** is a software command gate, not a safety-rated enable.
- **DỪNG TÁC VỤ / ABORT** blocks further task steps and stops jog; it is **not** an emergency stop and does not cancel motion already accepted by the controller. Manual commands can never clear an abort of a running task.
- Gripper command completion does not prove an object was gripped.
- Every robot run needs explicit operator confirmation (dialog defaults to *No*).
- Telemetry and visualization observe only; they never influence control.

Safe checks (no hardware, no network):

```bash
bash scripts/check_project.sh                      # compile + all pure tests + git checks
QT_QPA_PLATFORM=offscreen python3 -m unittest discover -s tests
```

---

## 3. Robot task contract

Operator-built step lists (spec `docs/superpowers/specs/2026-12-11-process-lists-design.md`), kinds Xuất / Nhập / Thường:

```text
Xuất (default):  open gripper -> [code, wait CONVOFF] -> camera pick -> tray place -> HOME -> [CONVON]
Nhập (default):  open gripper -> [code, wait CONVOFF] -> camera finds empty mold -> tray take -> drop in mold -> HOME -> [CONVON]
```

- The steps in brackets and the opening release are fixed. `processes/model.check_process` refuses unsafe orders (e.g. a MoveJoint right after a lone gripper step).
- Tray slots K1, K2, … are shared by all lists; each has a grip pose and a pose 100 mm straight above. Slot states (empty/full/unknown) are only remembered, not seen.
- A "may be holding an item" note (`cell_state.json`) survives restarts and blocks every run until the gripper is opened by hand or the operator confirms.
- "Chạy ngay" skips code and sensor and publishes nothing.
- The taught A/A'/B/B' cycle is still in the code (`tasks/pick_place.py`) but nothing calls it.

- **HOME** (degrees, set to the real cell by the owner): `[0, 0, 0, 90, 0, 90, 0]` in `kr810_gui/settings/motion.py`. Tests assert this exact value.
- Station/approach validation (`runtime/validation.py`): approach ≥ 10 mm above station, XY offset ≤ 8 mm, RPY difference ≤ 5°.
- **Start-pose gate**: a cycle (and MQTT arming) starts only within 3.0° (max joint error) of HOME or the source approach.
- Task stops at the first failed/aborted step, reports it, never retries or auto-recovers.
- Speeds: MoveJoint `TT_VEL` deg/s (1–30), MoveLinear `TT_VEL` mm/s (1–100). No synthetic durations.
- Gripper: digital output 1 = grip, 2 = release, 0.7 s pulse + 1.2 s settle (no physical feedback configured).
- Motion planning/MoveIt is intentionally postponed; MoveJoint transfer is not collision-checked.

---

## 4. Architecture

```text
GUI / Qt (kr810_gui/ui)                     Qt signals only
  ▼
RobotApplication (application/core.py)  — every application decision, no ROS/Qt/Paho
  ├── ProcessStateTracker  (process_state.py)  explicit FSM, validated transitions
  ├── MqttWorkflow         (mqtt_workflow.py)  explicit FSM, returns decisions
  ├── StatusPublishPolicy  (status_publisher.py)
  ├── MQTT route: mqtt/flow_config.py + runtime/mqtt_flow_config.py
  ├── telemetry: telemetry/recorder.py (read-only)
  └── PickPlaceTask (tasks/pick_place.py)
        ├── RecordingMotion → MotionController (robot/motion.py) → ros_motion + kord
        └── RecordingGripper → GripperController (robot/gripper.py) → gripper_client

Bindings (inject kord, ros_motion, gripper_client, mqtt_transport, jog publisher):
  RosNode(Node, RobotApplication)   ros_node.py         real robot: ROS 2, KORD helper, Paho
  OfflineBackend(RobotApplication)  offline/backend.py  simulated cell, loopback broker
```

### Module map

| Path | Responsibility |
|---|---|
| `main.py`, `kr810_gui/main.py` | rclpy + MultiThreadedExecutor (4 threads), `RosNode` + `RobotGUI`, Qt loop, shutdown |
| `kr810_gui/application/core.py` | `RobotApplication`: gates, manual commands, jog dead-man, preflight, start-pose gate, Phase 1 cycle, MQTT workflow handling, status, KORD/ROS feedback fusion, telemetry hooks |
| `kr810_gui/application/process_state.py` | `ProcessPhase`, `PHASE_TRANSITIONS`, `ProcessStateTracker` |
| `kr810_gui/application/mqtt_workflow.py` | `FlowState`, `FLOW_TRANSITIONS`, `MqttWorkflow` (arm / on_trigger / on_task_finished / on_done_published / cancel / expired) |
| `kr810_gui/application/status_publisher.py` | broker status: on change + 1 Hz heartbeat |
| `kr810_gui/ros_node.py` | ROS 2 binding only (~150 lines) |
| `kr810_gui/processes/` | step lists, safety check, tray, warehouse commands, cell memory (pure files) |
| `kr810_gui/application/process_control.py` | gates and start of a list, MQTT wait, slot teaching |
| `kr810_gui/tasks/process.py` | runs the steps of a list |
| `kr810_gui/tasks/pick_place.py` | route preparation/validation, step sequencing, `TaskEvent`/`TaskResult`, `check_start_pose` |
| `kr810_gui/robot/motion.py` | `move_joint` (continuous KORD gate), `move_linear`, `move_linear_delta`, watchdogs, abort handling |
| `kr810_gui/robot/gripper.py` | digital-output pulse grip/release |
| `kr810_gui/kord/realtime.py` | builds/starts `native/kord_joint_stream` (C++, read-only), parses `J,j1..j7,master`, liveness |
| `kr810_gui/ros/` | request construction, `SystemState` / `/joint_states` normalisation |
| `kr810_gui/mqtt/flow_config.py`, `transport.py` | route validation; Paho lifecycle (lazy import) |
| `kr810_gui/mqtt/protocol.py`, `validation.py` | legacy JSON interlock vocabulary (**not consumed** by the app) |
| `kr810_gui/runtime/` | taught points (atomic save), MQTT route repository, geometry validation |
| `kr810_gui/telemetry/recorder.py` | `CycleRecorder` (JSONL per cycle, background writer), `RecordingMotion`, `RecordingGripper` |
| `kr810_gui/telemetry/analysis.py` | loading, stats, ISO 9283 AP/RP, latency, reliability, Markdown/CSV |
| `kr810_gui/offline/` | `sandbox.py`, `robot_sim.py`, `backend.py`, `__main__.py` (offline GUI) |
| `kr810_gui/simulation/` | legacy JSON peripheral simulator (no robot imports; incompatible with MASTER flow) |
| `kr810_gui/settings/` | defaults per subsystem; env overrides (§7). `config.py` re-exports all |
| `kr810_gui/ui/` | Qt presentation (§5) |
| `kr810_gui/visualization/` | URDF/Xacro loading, asset cache, VTK viewer |
| `firmware/esp32_sensor_raw/` | ESP32: GPIO27 sensor (HIGH = object, via relay), debounce, non-retained `MASTER/CONVOFF` once per object |
| `scripts/` | `check_project.sh`, `analyze_telemetry.py`, `offline_experiment.py`, `attach_git_history.sh` |
| `original_reference/` | historical originals — do not modify |

### Threading model

- Qt main thread: all widgets. Background threads reach Qt **only via signals** on `RobotGUI`.
- ROS executor pool: subscriptions (`ReentrantCallbackGroup`s for state, motion, IO); 100 Hz jog timer; 1 Hz KORD supervisor.
- Task worker thread: one Phase 1 cycle (`_task_thread`); manual commands use short-lived workers.
- KORD helper: subprocess + reader threads. MQTT: Paho loop + flow-timeout monitor.
- Telemetry: one writer thread fed by a queue.

### State machines

Process phases: `IDLE → (WAITING_TRIGGER) → PREFLIGHT → RUNNING → DONE`, with `ABORT_REQUESTED → ABORTED`, `ERROR`; ERROR/ABORTED/ABORT_REQUESTED block new starts until RESET. Full table in `docs/ARCHITECTURE.md`. MQTT: `IDLE → WAIT_CONVOFF → ROBOT_TASK → DONE | ERROR | ABORTED`.

---

## 5. User interface (dark theme)

```text
┌ Header: KR810 Control · [Robot] [KORD] [MQTT] chips · ([GIẢ LẬP OFFLINE]) · [ĐIỀU KHIỂN] · [■ DỪNG TÁC VỤ] ┐
│ Status column          │  3D model (VTK) + camera toolbar  │  Tabs                                       │
│ · process state        │                                   │  Vận hành | Thủ công | MQTT | Lịch sử       │
│ · J1–J7, TCP, details  │                                   │                                             │
└──────────────────────────────── Nhật ký (timestamped log) ──────────────────────────────────────────────┘
```

| Tab | Content |
|---|---|
| **Vận hành** | run conditions · XUẤT / NHẬP / KHÁC, warehouse cell (Trái/Phải + number, preview of the start command and the end commands), list · tray states · speed Chậm/Vừa/Nhanh · start (confirmation defaults to No) · "Chạy ngay" · RESET |
| **Quy trình** | build lists (steps, points), teach tray slots; per slot "Thử đặt" / "Thử lấy" and "Dạy kiểu kẹp khay" (IMPORT grip offset, no motion) |
| **Thủ công** | Về HOME, gripper open/close, hold-to-jog J1–J7 and TCP X/Y/Z (dead-man), stop jog, TCP XYZ step, typed "Đi tới" target J1–J7 (MoveJoint) or X/Y/Z (MoveLinear, orientation kept, ≤ 300 mm per axis, Z ≥ 90 mm) |
| **MQTT** | broker status + IP/port "Kết nối" (saved, live reconnect) · "Gửi MQTT thử" (topic/payload, CONVON/CONVOFF quick-fill, last 5 sends; locked while a run is busy) · "Kho" (station letter/number, command topic, sensor wait) · trigger/completion topic+payload, apply & save / defaults, remote commands; offline: simulated ESP32 trigger button |
| **Camera gắp** | Vật / Khuôn: camera run, "Về tư thế chụp" (one MoveJoint, confirmed), live view with disc and mold markers, one-pass disc + mold calibration, separate wizards (collapsed), "Độ cao thả khi Nhập" (mold: trial to above the mold, touch/release Z), calibration check (on site / scale / repeat), comparison with the calibration photo, history and method (only with `KR810_CAMERA_PICK=1`) |
| **Lịch sử** | last 50 cycles from telemetry (time, direction, mode, result, duration, failing step) + summary |

UI files: `theme.py` (tokens, style sheet, helpers), `main_window.py` (layout, signals, jog keep-alive timer, model loading), `status_panel.py` (`render_status`, the only status→widget mapping), `run_panel.py`, `process_editor.py`, `warehouse_panel.py`, `mqtt_panel.py`, `history_panel.py`.

GUI must not own MQTT protocol vocabulary, taught-point JSON or telemetry parsing (enforced by tests).

---

## 6. MQTT

```text
Operator: Vận hành → "Chờ tín hiệu MQTT" → KÍCH HOẠT EXPORT/IMPORT → confirm   (start-pose gate)
  WAIT_CONVOFF   (timeout KR810_MQTT_CONVOFF_TIMEOUT_SEC, default 120 s)
  ← <trigger_topic> = <trigger_payload>   (default MASTER = CONVOFF, must be non-retained)
  ROBOT_TASK → preflight → PickPlaceTask (A→B or B→A)
  success → publish <done_topic> = <done_payload> (default MASTER = CONVON, retain=false) → DONE
  fault/abort → nothing published → ERROR / ABORTED (RESET required)
  abort while waiting → ABORTED · RESET while waiting → job cancelled
```

- Route stored in `~/.config/kr810_control/mqtt_flow.json` (`KR810_MQTT_FLOW_CONFIG_PATH`); validated by `mqtt/flow_config.py` (exact topics, no `+`/`#`/`$`, not under `warehouse/robot/…`, single-line payload ≤ 128 chars, completion ≠ trigger on the same topic). Refused while a job is armed or a task runs; an armed job keeps its route snapshot.
- Other topics: `warehouse/robot/command` (manual; `status`, `abort` always accepted), `warehouse/robot/status` (retained, on change + 1 Hz), `/completed`, `/fault`.
- Known limitation: the plain-text trigger has no job ID/timestamp → restrict broker access (auth/ACL).

---

## 7. Configuration and runtime data

Precedence: `.env.local` → process env → `kr810_gui/settings/` defaults. `.env.local` is git-ignored; never commit or print it.

| Variable | Default |
|---|---|
| `KR810_MQTT_HOST` / `_PORT` / `_USERNAME` / `_PASSWORD` | `localhost` / `1883` / empty / empty |
| `KR810_MQTT_PREFIX` / `KR810_MQTT_MASTER_TOPIC` | `warehouse/robot` / `MASTER` |
| `KR810_MQTT_CONVOFF_TIMEOUT_SEC` / `KR810_MQTT_QOS` | `120` / `1` |
| `KR810_KORD_ROBOT_IP` / `_PORT` / `_SESSION_ID` | `192.168.38.1` / `7582` / `1` |
| `KR810_PHASE1_POINTS_PATH` | `~/.config/kr810_control/phase1_points.json` |
| `KR810_MQTT_FLOW_CONFIG_PATH` | `~/.config/kr810_control/mqtt_flow.json` |
| `KR810_TELEMETRY_DIR` / `_ENABLED` / `_SAMPLE_HZ` | `~/.local/share/kr810_control/telemetry` / `1` / `20` |
| `KR810_OFFLINE_DIR` | `~/.local/share/kr810_control/offline` |
| `KR810_ROBOT_DESCRIPTION`, `KR810_MODEL_PATH` | empty (auto-discovery) |

Source-controlled (not env): HOME, motion limits/tolerances, phase-1 gate constants (`KORD_ARRIVAL_MAX_AGE_SEC` 0.35, `KORD_LOSS_TIMEOUT_SEC` 2.0, `JOG_DEADMAN_SEC` 0.3, `JOG_KEEPALIVE_MS` 100, `START_POSE_TOLERANCE_DEG` 3.0), gripper outputs/timing, ROS interface names, UI rates.

---

## 8. Application API used by the UI (`RobotApplication`)

| Method | Notes |
|---|---|
| `set_app_enabled(bool)` | disabling also stops jog and requests abort |
| `set_remote_enabled(bool)` | gate for MQTT manual commands |
| `request_abort()` / `reset_task()` | reset refused while motion/gripper/task active; reset cancels an armed MQTT wait |
| `home(speed)`, `move_point(joints, speed, name)` | manual MoveJoint; rejected while a task thread is alive |
| `cartesian_step(dx, dy, dz, speed)`, `move_linear_pose(...)` | manual MoveLinear |
| `gripper_open()`, `gripper_close()` | manual pulse |
| `jog_joint(index, velocity)`, `jog_keepalive(index)`, `stop_jog()` | jog with dead-man |
| `check_start_pose(direction, source_approach)` | `(ok, message)` start-pose gate |
| `run_phase1_pick_place(..., direction)` | robot-only cycle (start-pose gate + preflight) |
| `start_mqtt_pick_place_process(process, ...)` | arm EXPORT/IMPORT and wait for trigger |
| `get_mqtt_flow_config()` / `set_mqtt_flow_config(data)` | route API (§6) |
| `cycle_history(limit)`, `telemetry_directory()` | telemetry for the history tab |
| `get_current_joint()`, `get_current_tcp_pose()`, `has_fresh_state()`, `kord_feedback_live()` | state reads |
| offline only: `simulate_trigger(retained=False)` | publish the trigger into the loopback broker |

Status dict keys: `backend, robot_connected, ros, robot_state, robot_mode, motion_busy, gripper_busy, app_enabled, remote_enabled, mqtt_connected, mqtt_flow_active, mqtt_flow_process, mqtt_flow_state, mqtt_flow_job_id, mqtt_flow_last_event, mqtt_route, joint_source, system_state_age, joint_feedback_age, tcp_pos, tcp_rot, master_speed_pct, kord_live, process_state, process_step, process_error, process_phase, process_elapsed_sec`.

---

## 9. Offline backend

```bash
python3 -m kr810_gui.offline                   # GUI on the simulated cell, manual trigger button
python3 -m kr810_gui.offline --auto-trigger 2  # simulated ESP32 fires 2 s after arming
python3 scripts/offline_experiment.py --cycles 30 --mode mqtt --out ~/kr810_offline
```

- Same `RobotApplication` code as the real robot; simulated robot (constant-velocity MoveJoint/MoveLinear/jog, no IK — MoveLinear to a registered taught pose also moves the joints), simulated KORD (100 Hz), service clients, in-memory MQTT broker with retained messages, ESP32 + conveyor emulator (MASTER flow).
- Fault injection for tests: `robot.reject_next_motion`, `robot.stall_next_motion`, `sim_kord.dropout`, `robot.service_delay_sec`.
- Sandbox: runtime data + telemetry in `KR810_OFFLINE_DIR`; `configure_sandbox()` must run before settings import and refuses otherwise.

---

## 10. Telemetry and analysis

- File per cycle: `<KR810_TELEMETRY_DIR>/<YYYY-MM-DD>/<cycle_id>.jsonl`; records `cycle_start`, `step`, `motion`, `gripper`, `mqtt`, `sample` (20 Hz), `cycle_end` (schema `v: 1`).
- `python3 scripts/analyze_telemetry.py [DIR] --backend "ROS 2" --out results/ [--plots]` → `report.md`, `cycles.csv`, `stations.csv`, PNGs.
- ISO 9283 AP/RP are computed from the **controller-reported** TCP after confirmed MoveLinear arrival — state this limitation in any report. Physical experiment procedures: `docs/EXPERIMENT_PLAN.md`.

---

## 11. Tests

All tests are pure and safe (no ROS graph, robot, broker or real runtime file).

| File | Covers |
|---|---|
| `test_robot_contract.py`, `test_settings.py` | HOME, hybrid sequence, core/RosNode boundary, defaults |
| `test_pick_place_task.py` | step order both directions, stop on first failure |
| `test_robot_controllers.py`, `test_kord_realtime.py` | arrival logic, KORD parsing/liveness |
| `test_safety_gates.py` | continuous KORD gate, jog dead-man, start-pose gate, KORD loss mid MQTT cycle |
| `test_process_state.py`, `test_mqtt_workflow.py`, `test_status_publisher.py` | explicit state machines and status policy |
| `test_offline_backend.py`, `test_offline_sandbox.py` | end-to-end cycles/MQTT on the simulated cell, sandbox guard |
| `test_telemetry.py` | recorder, ISO 9283 math, analysis of offline cycles |
| `test_manual_command_abort.py` | manual commands cannot clear a running task's abort |
| `test_mqtt_flow_config.py`, `test_mqtt_wiring.py`, `test_mqtt_*`, `test_peripheral_simulator.py`, `test_esp32_firmware_contract.py` | route, wiring, transport, legacy protocol/simulator, firmware |
| `test_gui_architecture.py`, `test_history_panel.py`, `test_visualization_architecture.py` | UI boundaries, gates, confirmation default No, history tab (need PySide6) |
| `test_taught_points.py`, `test_ros_adapters.py` | runtime data and ROS adapters |

---

## 12. Known open issues (as of this revision)

| Sev | Where | Issue |
|---|---|---|
| P1 | phase-1 gates | implemented and tested offline, **pending physical validation** (`docs/EXPERIMENT_PLAN.md` T1–T5) |
| P1 | MQTT trigger | plain-text trigger has no job ID/timestamp; any client on the trigger topic can start an armed task → broker auth/ACL |
| P2 | gripper | no physical grip feedback (3FG25 width/force not integrated) |
| P2 | `mqtt/protocol.py`, `validation.py`, `simulation/` | legacy JSON interlock chain kept but unused |
| P2 | offline kinematics | no IK; MoveLinear to non-taught poses moves only the TCP in the model |

---

## 13. How to work on this repo (for agents)

1. Read `AGENTS.md`, this file, `docs/ROADMAP.md` and the contract tests for the area you touch.
2. Explain root cause → name exact files/functions → smallest patch.
3. Keep boundaries: decisions in `application/`, hardware in bindings, GUI never owns protocol/JSON/telemetry parsing, observers never decide.
4. Prove behaviour on the offline backend (add a test in `tests/test_offline_backend.py` style); run `bash scripts/check_project.sh`; show the diff.
5. Do not run anything that moves the robot or publishes process MQTT; prepare a physical test plan instead.
6. Bug reports: severity P0/P1/P2, file, class/function, root cause, impact, proposed fix.

Glossary: **KORD** — Kassow realtime API; **TP** — Teach Pendant; **TCP** — tool centre point; **TT_VEL** — velocity-based motion target; **EXPORT/IMPORT** — A→B / B→A; **CONVOFF/CONVON** — default conveyor stop/resume payloads; **AP/RP** — ISO 9283 pose accuracy / repeatability.
