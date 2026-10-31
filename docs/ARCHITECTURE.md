# Architecture

## Dependency direction

```text
GUI / Qt (ui/)                         offline GUI: python3 -m kr810_gui.offline
  |  Qt signals only                          |
  v                                           v
RobotApplication (application/core.py)  <-- same class, different hardware binding
  |-- ProcessStateTracker  (application/process_state.py)   explicit FSM
  |-- MqttWorkflow         (application/mqtt_workflow.py)   explicit FSM
  |-- StatusPublishPolicy  (application/status_publisher.py)
  |-- MQTT route: mqtt/flow_config.py + runtime/mqtt_flow_config.py
  |-- telemetry (read-only): telemetry/recorder.py
  `-- PickPlaceTask (tasks/pick_place.py)
        |-- RecordingMotion -> MotionController (robot/motion.py)
        |                        |-- ros_motion  (MoveJoint / MoveLinear clients)
        |                        `-- kord        (direct realtime feedback)
        `-- RecordingGripper -> GripperController (robot/gripper.py)
                                 `-- gripper_client (digital output service)

Hardware bindings (inject kord, ros_motion, gripper_client, mqtt_transport, jog publisher):
  ros_node.RosNode(Node, RobotApplication)      -> ROS 2 + KORD helper + Paho  (real robot)
  offline.backend.OfflineBackend(RobotApplication) -> offline/robot_sim.py      (no hardware)

Realtime state -> GUI status/joints -> Visualization viewer (read-only)
Telemetry files -> telemetry/analysis.py -> scripts/analyze_telemetry.py, GUI history tab
```

Visualization and telemetry are presentation/observation paths: they consume
state but cannot make workflow, motion, gripper, MQTT or taught-point decisions.

## Module responsibilities

- `settings/`: source defaults and environment-backed machine settings, grouped by subsystem. `config.py` is the compatibility re-export.
- `application/core.py`: **all application logic** — software gates, manual commands, preflight, start-pose gate, pick/place cycle, MQTT workflow handling, status aggregation, realtime-feedback fusion, jog dead-man. No ROS, Qt or Paho imports.
- `application/process_state.py`: `ProcessPhase` enum, `PHASE_TRANSITIONS` table, thread-safe `ProcessStateTracker` (cycle clock). Invalid transitions are rejected and logged.
- `application/mqtt_workflow.py`: `FlowState` enum, `FLOW_TRANSITIONS`, `MqttWorkflow` returning decisions (start task / ignore / reject / publish completion). Side effects stay in the core.
- `application/status_publisher.py`: retained MQTT status only on meaningful change or 1 Hz heartbeat.
- `application/remote_commands.py`: decodes `<prefix>/command` payloads into core calls.
- `ros_node.py`: thin ROS 2 binding (subscriptions, clients, jog publisher, timers, KORD adapter, Paho transport).
- `mqtt/`: `flow_config.py` (operator-selectable route + validation), `transport.py` (Paho lifecycle, lazy import), `protocol.py` / `validation.py` (legacy JSON interlock vocabulary, not consumed by the application).
- `runtime/`: taught-point repository, MQTT route repository, pure station/approach geometry validation.
- `ros/`: ROS request construction and state normalisation. No workflow policy.
- `kord/`: native helper lifecycle, stdout parsing, liveness. ROS fallback is not direct KORD.
- `robot/`: `MotionController` (service handling + physical arrival, continuous KORD gate for MoveJoint), `GripperController` (digital-output pulse).
- `tasks/`: direction-independent A↔B sequencing, `check_start_pose`.
- `telemetry/`: `recorder.py` (JSONL per cycle, background writer, never raises), `analysis.py` (cycle time, ISO 9283 AP/RP, latency, reliability, Markdown/CSV).
- `offline/`: `sandbox.py` (redirect runtime data; must run before settings import), `robot_sim.py` (simulated robot, KORD, services, loopback broker, ESP32/conveyor cell), `backend.py` (`OfflineBackend`), `__main__.py` (offline GUI).
- `simulation/`: legacy JSON peripheral simulator (no robot dependencies; not compatible with the MASTER flow).
- `ui/`: `theme.py`, `main_window.py`, `status_panel.py`, `process_controls.py`, `mqtt_panel.py`, `history_panel.py`, `teach_controls.py`. Cross-thread updates enter widgets through Qt signals.
- `visualization/`: asset discovery/cache, URDF/Xacro model and transforms, VTK rendering.

## State machines

### Process phase (application/process_state.py)

| From \ To | IDLE | WAITING_TRIGGER | PREFLIGHT | RUNNING | ABORT_REQUESTED | DONE | ERROR | ABORTED |
|---|---|---|---|---|---|---|---|---|
| IDLE | ✓ | ✓ | ✓ | | | | ✓ | |
| WAITING_TRIGGER | ✓ (RESET) | ✓ | ✓ | | | | ✓ | ✓ |
| PREFLIGHT | | | ✓ | ✓ | ✓ | | ✓ | ✓ |
| RUNNING | | | | ✓ | ✓ | ✓ | ✓ | ✓ |
| ABORT_REQUESTED | | | | | ✓ | ✓ | ✓ | ✓ |
| DONE | ✓ | ✓ | ✓ | | | ✓ | ✓ | |
| ERROR | ✓ (RESET) | | | | | | ✓ | |
| ABORTED | ✓ (RESET) | | | | | | | ✓ |

State strings map to phases: `IDLE`, `MQTT_WAIT_CONVOFF` (waiting), `MQTT_ROBOT_TASK`/`STARTING` (preflight), any `STEP_*` (running), `ABORT_REQUESTED`, `DONE`, `ERROR`, `ABORTED`. New cycles are refused in ERROR / ABORTED / ABORT_REQUESTED until RESET.

### MQTT workflow (application/mqtt_workflow.py)

`IDLE → WAIT_CONVOFF → ROBOT_TASK → DONE | ERROR | ABORTED`, with `WAIT_CONVOFF → ERROR` (timeout/fail) and `→ ABORTED` (abort/reset), and re-arming from any terminal state.

## Compatibility surfaces

`config.py`, `gui.py`, `model_viewer.py` remain lightweight re-exports. `RobotApplication` keeps the narrow wrappers used by the GUI and earlier callers (`_execute_move`, `_execute_linear_target`, `home`, `move_point`, ...). The status-dictionary keys and state strings are unchanged.

## Realtime and motion completion

Direct KORD is the required automated MoveJoint feedback source. Arrival is only counted while KORD is live (sample age ≤ `KORD_ARRIVAL_MAX_AGE_SEC`); a KORD loss lasting `KORD_LOSS_TIMEOUT_SEC` after the service answered fails the move. ROS `/joint_states` supports display only. A ROS service response alone never completes a motion.

## Runtime, telemetry and presentation isolation

Taught points and the MQTT route are external runtime data (`~/.config/kr810_control/`). Telemetry is measurement data (`~/.local/share/kr810_control/telemetry/`). The GUI requests repository operations and never parses those files. The offline backend redirects all three to a sandbox and refuses to start if settings were imported with the real paths.

## Project tree

```text
.
|-- AGENTS.md, README.md
|-- docs/            APP_OVERVIEW, ARCHITECTURE, CONFIGURATION, MQTT_PROTOCOL,
|                    ROBOT_TASK, ROADMAP, EXPERIMENT_PLAN, legacy_v2_v4/
|-- kr810_gui/
|   |-- application/ core.py, process_state.py, mqtt_workflow.py, status_publisher.py, remote_commands.py
|   |-- kord/  mqtt/  native/  robot/  ros/  runtime/  settings/  tasks/
|   |-- offline/     sandbox.py, robot_sim.py, backend.py, __main__.py
|   |-- simulation/  (legacy JSON peripheral simulator)
|   |-- telemetry/   recorder.py, analysis.py
|   |-- ui/  visualization/
|   `-- config.py, gui.py, main.py, model_viewer.py, ros_node.py
|-- firmware/esp32_sensor_raw/
|-- scripts/         check_project.sh, analyze_telemetry.py, offline_experiment.py,
|                    attach_git_history.sh, peripheral_simulator.py
|-- tests/
|-- launch/, models/kr810/, original_reference/, resource/
`-- main.py, package.xml, setup.cfg, setup.py
```
