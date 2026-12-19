# KR810 Control

Operator GUI and process orchestration for a real Kassow KR810 collaborative robot with an OnRobot Quick Changer and 3FG25 gripper. The supported deployment is Ubuntu 22.04 with ROS 2 Humble.

## Safety

This repository controls physical hardware. Never run motion, gripper, KORD-command, or MQTT interlock tests as part of routine development. A ROS service response is not proof of arrival; automated motion completes only after the service handling and physical realtime feedback both succeed. APP ENABLE is a software command gate, not a safety-rated enable, and software ABORT is not an emergency stop.

Physical tests require an explicit test plan and operator approval. Preserve Teach Pendant and hardware safety behavior.

## Start the application

The normal launcher loads optional machine overrides from the ignored `.env.local`, sources the ROS workspaces, and starts the GUI:

```bash
bash run_phase1.sh
```

Equivalent manual startup, after sourcing the required ROS environments, is:

```bash
python3 main.py
```

Do not use application startup as a unit-test command on a machine connected to the robot.

## Offline simulation (no robot, ROS or broker)

The same application core runs on a simulated cell, with runtime data in a sandbox:

```bash
python3 -m kr810_gui.offline                   # GUI; MQTT tab has a simulated ESP32 trigger button
python3 -m kr810_gui.offline --auto-trigger 2  # simulated ESP32 fires 2 s after EXPORT/IMPORT is armed
```

## Telemetry and analysis (thesis)

Every cycle is recorded read-only to `~/.local/share/kr810_control/telemetry/<date>/<cycle>.jsonl`.

```bash
python3 scripts/analyze_telemetry.py --backend "ROS 2" --out results/ --plots
python3 scripts/offline_experiment.py --cycles 30 --mode mqtt --out ~/kr810_offline   # validate the chain offline
```

Physical test and experiment procedures: [docs/EXPERIMENT_PLAN.md](docs/EXPERIMENT_PLAN.md). Roadmap and status: [docs/ROADMAP.md](docs/ROADMAP.md).

## Architecture

The GUI delegates process decisions to `RobotApplication` (`application/core.py`), which is bound to the real robot by `RosNode` and to a simulated cell by `OfflineBackend`. The process and MQTT workflows are explicit state machines. Bidirectional sequencing is owned by `PickPlaceTask`, actuation behavior by `MotionController` and `GripperController`, ROS message/service details by ROS adapters, and direct physical feedback by the KORD adapter. MQTT settings, protocol, validation, and Paho transport are separate modules. Taught-point persistence is isolated behind a repository. Visualization is an independent presentation path.

See [docs/APP_OVERVIEW.md](docs/APP_OVERVIEW.md) for a complete overview (also intended as context for other agents), plus [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) and [docs/ROBOT_TASK.md](docs/ROBOT_TASK.md).

For the real-ESP32 plus simulated-PLC integration path, see
[docs/ESP32_INTEGRATION_ANALYSIS.md](docs/ESP32_INTEGRATION_ANALYSIS.md) and
[docs/PERIPHERAL_SIMULATOR.md](docs/PERIPHERAL_SIMULATOR.md).
The supplied lab profile consumes fresh `MASTER/CONVOFF`, simulates the missing
conveyor-stop acknowledgement, and emits plain `MASTER/CONVON` only after a
successful physical robot task.

## Configuration and runtime data

- `.env.local`: ignored machine-specific overrides and credentials
- `.env.example`: safe configuration template
- `kr810_gui/settings/`: source-controlled defaults
- `~/.config/kr810_control/phase1_points.json`: old cell taught points (no longer read)
- `~/.config/kr810_control/{processes/,tray.json,process_codes.json,cell_state.json}`: process lists and cell data
- `models/kr810/`: project-local portable visualization model when present
- `~/.config/kr810_control/mqtt_flow.json`: operator-selected MQTT trigger/completion route
- `~/.local/share/kr810_control/telemetry/`: cycle telemetry (measurement data)
- `~/.cache/kr810_control/visualization/`: optional generated visualization cache

Never commit `.env.local` or overwrite the taught-point file during development. See [docs/CONFIGURATION.md](docs/CONFIGURATION.md) and [docs/MQTT_PROTOCOL.md](docs/MQTT_PROTOCOL.md).

## Safe development checks

These checks are pure and do not require a robot, ROS graph, KORD connection, broker, ESP32, or PLC:

```bash
bash scripts/check_project.sh        # compile + all pure tests + git checks
```

## Git workflow

Keep `main` as the known-working baseline. Use a feature branch for substantial work, make small reviewed commits, run the complete pure test suite after each commit, and never create copied project directories such as `v2` or `final_fixed`. Do not modify `original_reference/` unless explicitly requested.

Historical commissioning notes and checklists remain in the top-level phase documents and `docs/legacy_v2_v4/`; they are not the current architecture specification.
