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

## Architecture

The GUI delegates process decisions to `RosNode` and application APIs. Bidirectional sequencing is owned by `PickPlaceTask`, actuation behavior by `MotionController` and `GripperController`, ROS message/service details by ROS adapters, and direct physical feedback by the KORD adapter. MQTT settings, protocol, validation, and Paho transport are separate modules. Taught-point persistence is isolated behind a repository. Visualization is an independent presentation path.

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
- `~/.config/kr810_control/phase1_points.json`: safety-critical cell taught points
- `models/kr810/`: project-local portable visualization model when present
- `~/.cache/kr810_control/visualization/`: optional generated visualization cache

Never commit `.env.local` or overwrite the taught-point file during development. See [docs/CONFIGURATION.md](docs/CONFIGURATION.md) and [docs/MQTT_PROTOCOL.md](docs/MQTT_PROTOCOL.md).

## Safe development checks

These checks are pure and do not require a robot, ROS graph, KORD connection, broker, ESP32, or PLC:

```bash
QT_QPA_PLATFORM=offscreen python3 -m unittest discover -s tests
python3 -m compileall -q kr810_gui tests
QT_QPA_PLATFORM=offscreen python3 -c "import kr810_gui.gui; import kr810_gui.visualization"
git diff --check
```

## Git workflow

Keep `main` as the known-working baseline. Use a feature branch for substantial work, make small reviewed commits, run the complete pure test suite after each commit, and never create copied project directories such as `v2` or `final_fixed`. Do not modify `original_reference/` unless explicitly requested.

Historical commissioning notes and checklists remain in the top-level phase documents and `docs/legacy_v2_v4/`; they are not the current architecture specification.
