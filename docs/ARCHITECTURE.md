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

Calibration check and grips (spec `2026-12-16-calibration-check-and-grips-design.md`): the worker also reports the newest
whole mold on the preview (`"place"`, display only) and has a `compare` command (fixed-background shift of saved photos,
pixels only). `application/calibration_check.py` runs the three checks (on site: photo only; scale: ±20 mm; repeat:
5 × HOME ↔ capture pose) through `tasks/calibration_check.py` and logs them; it never writes a calibration.
`camera_pick/history.py` rebuilds the calibration history from the backups. `application/camera_pick_combined.py`
(`CombinedWizard`, a `CameraPickWizard` subclass) calibrates disc and mold in one pass (`summarize_pair`,
`WizardMotions.measure_scale_pair`, `storage.install_calibrations`: both validated before either is written).
`processes/import_grip.py` holds the IMPORT grip; `tasks/process.py` takes at slot Z + offset, raises every height
while holding with that grip by max(0, offset), releases at the taught Z, and in `drop_trial` stops above the mold.
UI: `ui/calibration_check_panel.py`, `ui/combined_wizard_card.py`, `ui/import_height_card.py`.
Visualization and telemetry are presentation/observation paths: they consume
state but cannot make workflow, motion, gripper, MQTT or taught-point decisions.

## Module responsibilities

- `settings/`: source defaults and environment-backed machine settings, grouped by subsystem. `config.py` is the compatibility re-export.
- `application/core.py`: **all application logic** — software gates, manual commands, preflight, start-pose gate, pick/place cycle, MQTT workflow handling, status aggregation, realtime-feedback fusion, jog dead-man. No ROS, Qt or Paho imports.
- `application/process_state.py`: `ProcessPhase` enum, `PHASE_TRANSITIONS` table, thread-safe `ProcessStateTracker` (cycle clock). Invalid transitions are rejected and logged.
- `application/mqtt_workflow.py`: `FlowState` enum, `FLOW_TRANSITIONS`, `MqttWorkflow` returning decisions (start task / ignore / reject / publish completion). Side effects stay in the core.
- `application/process_control.py`: operator-built lists — gates, gripper opening, warehouse commands, MQTT wait, tray teaching; runs `tasks/process.py`.
- `application/status_publisher.py`: retained MQTT status only on meaningful change or 1 Hz heartbeat.
- `application/remote_commands.py`: decodes `<prefix>/command` payloads into core calls.
- `ros_node.py`: thin ROS 2 binding (subscriptions, clients, jog publisher, timers, KORD adapter, Paho transport).
- `mqtt/`: `flow_config.py` (operator-selectable route + validation), `transport.py` (Paho lifecycle, lazy import), `protocol.py` / `validation.py` (legacy JSON interlock vocabulary, not consumed by the application).
- `runtime/`: taught-point repository, MQTT route repository, pure station/approach geometry validation.
- `ros/`: ROS request construction and state normalisation. No workflow policy.
- `kord/`: native helper lifecycle, stdout parsing, liveness. ROS fallback is not direct KORD.
- `robot/`: `MotionController` (service handling + physical arrival, continuous KORD gate for MoveJoint), `GripperController` (digital-output pulse), `go_to.py` (pure checks and one/two-leg plan of the manual "Đi tới"; commands are `RobotApplication.go_to_joints` / `go_to_xyz`).
- `processes/`: pure model/files of lists, tray, warehouse commands and cell memory.
- `tasks/`: `process.py` (steps of a list), `camera_pick.py` (locate / descend), `pick_place.py` (old A↔B cycle, not called), `check_start_pose`.
- `telemetry/`: `recorder.py` (JSONL per cycle, background writer, never raises), `analysis.py` (cycle time, ISO 9283 AP/RP, latency, reliability, Markdown/CSV), `pose_capture.py` (operator-requested at-rest (joints, TCP) capture for S2).
- `offline/`: `sandbox.py` (redirect runtime data; must run before settings import), `robot_sim.py` (simulated robot, KORD, services, loopback broker, ESP32/conveyor cell), `backend.py` (`OfflineBackend`), `__main__.py` (offline GUI).
- `simulation/`: legacy JSON peripheral simulator (no robot dependencies; not compatible with the MASTER flow).
- `ui/`: `theme.py`, `main_window.py`, `status_panel.py`, `run_panel.py` (Vận hành), `process_editor.py` (Quy trình), `warehouse_panel.py`, `mqtt_panel.py`, `history_panel.py`, `manual_panel.py` (Manual tab: jog, BASE step, "Đi tới"), `speed_row.py`, `kinematics_panel.py`, `camera_pick_panel.py`. Cross-thread updates enter widgets through Qt signals.
- `visualization/`: asset discovery/cache, URDF/Xacro model and transforms, VTK rendering.
- `kinematics/` (observer only, numpy): KR810 chain from the checked-in description (`models/kr810/kr810_portable.urdf`), forward kinematics, geometric Jacobian, singularity measure (condition number; thresholds 17/30 from MoveIt Servo Humble), standard DH table, damped-least-squares IK. Nominal model: no tool, not calibrated, joint-zero convention vs. the controller not yet verified. Only `application/core.py` uses it on the command path, and only the model loader and `kinematics/motion_checks.py` (contract test): S3 pre-send checks for the MoveLinear XYZ step (fresh TCP ≤ 0.5 s, settled robot, singularity guard along the straight line: refuse at condition ≥ 30, cap 10 mm/s from 17, hold the last commanded orientation), S4 optional IK → MoveJoint step (locked until `KR810_TOOL_OFFSET_MM` from a passing S2; live KORD; model-vs-controller TCP ≤ 1 mm before, ≤ 2 mm after arrival or the mode disables itself) and the S5 Cartesian-jog slow-down; these only refuse or slow an operator request. S5 press-and-hold Cartesian jog (`/kr/motion/jog_linear`) shares the joint jog's `_jog_lock`, dead-man, zero latch and arbitration, and publishes no velocity until `SelectJoggingFrame(BASE)` for that jog answered success. `ui/manual_panel.py` is the Manual-tab UI; `ui/kinematics_panel.py` shows the DH table read-only in the "Động học" tab. `kinematics/validation.py` + `scripts/validate_kinematics.py` (S2, read-only) check the nominal model against recorded real-robot (joints, TCP) pairs: tool/base offset, joint sign convention, zero-offset diagnosis, reported Euler convention; explicit input paths only, offline-simulation cycles skipped. Option A input: the "Ghi tư thế" card in the same tab (`telemetry/pose_capture.py`, observer only) reads joints (live direct KORD, ≤ 0.3 s) and controller TCP via the core getters while the operator holds the robot still after jogging it with the Teach Pendant; it refuses while the app moves the robot/gripper, jogs, or feedback is stale, requires ≥ 10 samples over ≥ 0.45 s within 0.05°/0.05 mm, and appends the averaged pair to `<POSE_CAPTURE_DIR>/<day>/poses_<time>.jsonl` (new file per session, never overwritten, never inside the telemetry directory or onto the taught-point/route files). No command path imports it (contract test).

## State machines

### Process phase (application/process_state.py)

| From \ To | IDLE | WAITING_TRIGGER | PREFLIGHT | RUNNING | ABORT_REQUESTED | DONE | ERROR | ABORTED |
|---|---|---|---|---|---|---|---|---|
| IDLE | ✓ | ✓ | ✓ | | | | ✓ | |
| WAITING_TRIGGER | ✓ (RESET) | ✓ | ✓ | | | | ✓ | ✓ |
| PREFLIGHT | | ✓ (list: gripper opened) | ✓ | ✓ | ✓ | | ✓ | ✓ |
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

Taught points and the MQTT route are external runtime data (`~/.config/kr810_control/`). Telemetry is measurement data (`~/.local/share/kr810_control/telemetry/`). Captured validation poses are separate measurement data (`~/.local/share/kr810_control/pose_capture/`, `KR810_POSE_CAPTURE_DIR`), written only when the operator presses "Ghi tư thế". The GUI requests repository operations and never parses those files. The offline backend redirects all of them to a sandbox and refuses to start if settings were imported with the real paths.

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
|   |-- telemetry/   recorder.py, analysis.py, pose_capture.py
|   |-- ui/  visualization/
|   `-- config.py, gui.py, main.py, model_viewer.py, ros_node.py
|-- firmware/esp32_sensor_raw/
|-- scripts/         check_project.sh, analyze_telemetry.py, offline_experiment.py,
|                    attach_git_history.sh, peripheral_simulator.py
|-- tests/
|-- launch/, models/kr810/, original_reference/, resource/
`-- main.py, package.xml, setup.cfg, setup.py
```

### Camera-centred pick (phase 1, `KR810_CAMERA_PICK=1`)

Spec: `docs/superpowers/specs/2026-12-08-camera-pick-design.md`. `vision/worker/camera_pick_worker.py`
runs in the vision venv (`python -I`), owns the C920 (found by name, focus locked) and the model, and
returns pixels only over JSON lines; `vision/worker_client.py` gives every request an id and a timeout
and kills a stuck worker. `camera_pick/` (pure NumPy) validates the runtime calibration and turns a
pixel into robot targets (`d = (R - C) + M·(ref - p)`) and summarises 15 fresh frames. At the capture pose the worker also phase-correlates a fixed-machinery strip with the calibration's background photo; the task refuses a shift > 3 px or a match < 0.7 (camera mount or capture pose changed).
`tasks/camera_pick.py` sequences MoveJoint capture → measure → limits → verify loop (≤ 3, ≤ 1 mm) →
approach → descend, through the same `RecordingMotion` API as Phase 1, stopping at the first failed
gate. `RobotApplication.camera_pick_to_grip()` adds the task claim, abort epoch, start-pose gate
(HOME or capture pose), preflight and telemetry; `ui/camera_pick_panel.py` is the tab. The gripper is
never actuated by this path. Import boundaries are contract-tested (`tests/test_vision_architecture.py`).

Workspace wizard (spec `2026-12-09-camera-pick-wizard-design.md`): `application/camera_pick_wizard.py` keeps the draft and
runs its motion steps as normal tasks through `tasks/camera_pick_wizard.py` (`WizardMotions`: lift + capture +
reference, scale moves planned by the wizard up to ±40 mm); `camera_pick/` adds `scale_fit.py`, `limits.py` (reach scan over
`check_linear_path`, kept in core), `storage.py` (validated install with backup, `verified` flag) and `overlay.py`
(marker positions shared by the Qt tab and the webserver Tkinter app). Since spec `2026-12-09-camera-centre-target-design.md`
`camera_pick.calibration.solve` puts the verify pose at `C + d + s` (camera centre over the disc, `s = M (c0 - ref)`)
and reports `from_camera_mm`, the value the verify loop passes on; the pick pose `N + d` is unchanged.
Run speeds (spec `2026-12-09-camera-pick-speeds-design.md`): `camera_pick/speeds.py` validates (refuse, never clamp),
loads and atomically saves them; the tab passes the values shown in its confirmation to `camera_pick_to_grip(speeds)`,
which checks them again and fixes them in the `CameraPickTask` for that run.
