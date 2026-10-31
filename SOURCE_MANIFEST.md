# KR810 full source manifest

> 2026-10-31: this exported copy now carries a Git history (`main` = baseline of
> this copy, `feature/roadmap-phases` = roadmap phases 0-4). See
> `docs/ROADMAP.md` §8. The original repository referenced below
> (`/home/kha/Projects/kr810_control`) was not modified; apply the phase patches
> there with `git am` if desired.

## Source identity

- Project root: `/home/kha/Projects/kr810_control`
- Git branch: `refactor/project-architecture`
- Git commit: `c8188eab16de2b82368806d5a566f68b11ba858a`
- Exported at: 2026-08-16T14:41:16+07:00
- Archive root: `kassow_robot_full_source/`
- Working tree: modified files present and intentionally exported as the current source of truth.

This exported copy was augmented on 2026-08-17 with the reviewed ESP32
detect-only firmware and the safe-by-default peripheral simulator. The
augmentation did not modify `original_reference/`, robot motion, gripper,
taught-point, or safety-limit code.

Modified source/test files included from the current working tree:

- `kr810_gui/ros_node.py`
- `kr810_gui/ui/main_window.py`
- `kr810_gui/ui/process_controls.py`
- `tests/test_gui_architecture.py`
- `tests/test_robot_controllers.py`
- `.env.simulator.example`
- `docs/ESP32_INTEGRATION_ANALYSIS.md`
- `docs/PERIPHERAL_SIMULATOR.md`
- `firmware/esp32_sensor_raw/`
- `kr810_gui/simulation/`
- `scripts/peripheral_simulator.py`
- `tests/test_esp32_firmware_contract.py`
- `tests/test_peripheral_simulator.py`

## Included scope

- Complete repository working tree except the exclusions below.
- Python ROS 2 package, launch file, package metadata, shell scripts, native KORD C++ source and compiled helper.
- Tests, documentation, configuration templates, repo-local JSON data, URDF and all visualization STL meshes.
- `original_reference/` is included unchanged.
- `models/kr810/` is included intentionally because visualization assets were explicitly requested.
- `.env.example` is included; `.env.local` is not.
- `.env.simulator.example` is included with the lab broker/topic settings and
  no credentials.
- `firmware/esp32_sensor_raw/` contains the `.ino`, source-controlled MQTT
  configuration, documentation, and a placeholder-only secrets template.
- `kr810_gui/simulation/` and `scripts/peripheral_simulator.py` contain the
  MQTT protocol adapter and conveyor simulator.

No `src/` directory, PLC source, RViz config, Xacro file, YAML file, or
`CMakeLists.txt` exists under the project root. These were not omitted by
filtering.

The external runtime file `~/.config/kr810_control/phase1_points.json` is outside the project root and was not accessed or included.

## Excluded paths and patterns

Actual excluded paths present in the source tree:

- `.git/` — Git database and history storage.
- `.env.local` — machine-local environment and credentials.
- `.agents/` and `.codex/` — empty generated tool directories.
- Every `__pycache__/` directory and all `*.pyc` / `*.pyo` files.

The export filter also excludes these generated or sensitive patterns if present:

- `build/`, `install/`, `log/`, `logs/`
- `.pytest_cache/`, `.venv/`, `node_modules/`
- `.cache/`, `.mypy_cache/`, `.ruff_cache/`, `.tox/`, `.nox/`, `htmlcov/`
- Coverage data, editor backups, temporary files, core dumps and OS metadata.
- `.env`, private-key/certificate formats and the generated output ZIP itself.

## Secret redaction

No real hard-coded Wi-Fi password, MQTT password, API token, private key or private certificate was detected in the exported source.

A dummy MQTT password fixture was conservatively redacted in the exported copy only:

- `tests/test_mqtt_transport.py:67`
- `tests/test_mqtt_transport.py:83`

Both values are `<REDACTED>` in this archive. The original repository file was not modified.

## Directory tree

In addition to the historical repository tree below, this augmented export
includes:

```text
kassow_robot_full_source/
├── firmware/esp32_sensor_raw/
│   ├── README.md
│   ├── esp32_sensor_raw.ino
│   ├── mqtt_config.h
│   └── secrets.example.h
├── kr810_gui/simulation/
│   ├── __init__.py
│   ├── cli.py
│   └── peripherals.py
├── scripts/peripheral_simulator.py
├── tests/test_esp32_firmware_contract.py
├── tests/test_peripheral_simulator.py
└── .env.simulator.example
```

```text
kassow_robot_full_source/
├── data/
│   ├── .gitkeep
│   └── phase1_points.json
├── docs/
│   ├── legacy_v2_v4/
│   │   ├── PHASE1_5STEP_CHANGE.md
│   │   ├── PHASE1_HORIZONTAL_SAFE_CHANGE.md
│   │   ├── PHASE1_SAFE_TRANSIT_CHANGE.md
│   │   └── PHASE1_V4_ORIENTATION_WATCHDOG.md
│   ├── ARCHITECTURE.md
│   ├── CONFIGURATION.md
│   ├── MQTT_PROTOCOL.md
│   └── ROBOT_TASK.md
├── kr810_gui/
│   ├── application/
│   │   ├── __init__.py
│   │   └── remote_commands.py
│   ├── kord/
│   │   ├── __init__.py
│   │   └── realtime.py
│   ├── mqtt/
│   │   ├── __init__.py
│   │   ├── protocol.py
│   │   ├── transport.py
│   │   └── validation.py
│   ├── native/
│   │   ├── kord_joint_stream
│   │   └── kord_joint_stream.cpp
│   ├── robot/
│   │   ├── __init__.py
│   │   ├── gripper.py
│   │   └── motion.py
│   ├── ros/
│   │   ├── __init__.py
│   │   ├── services.py
│   │   └── state.py
│   ├── runtime/
│   │   ├── __init__.py
│   │   ├── taught_points.py
│   │   └── validation.py
│   ├── settings/
│   │   ├── __init__.py
│   │   ├── app.py
│   │   ├── gripper.py
│   │   ├── kord.py
│   │   ├── model.py
│   │   ├── motion.py
│   │   ├── mqtt.py
│   │   ├── ros.py
│   │   ├── runtime.py
│   │   └── ui.py
│   ├── tasks/
│   │   ├── __init__.py
│   │   └── pick_place.py
│   ├── ui/
│   │   ├── __init__.py
│   │   ├── main_window.py
│   │   ├── process_controls.py
│   │   ├── status_panel.py
│   │   └── teach_controls.py
│   ├── visualization/
│   │   ├── __init__.py
│   │   ├── assets.py
│   │   ├── model.py
│   │   └── viewer.py
│   ├── __init__.py
│   ├── config.py
│   ├── gui.py
│   ├── main.py
│   ├── model_viewer.py
│   └── ros_node.py
├── launch/
│   └── kr810_gui.launch.py
├── models/
│   └── kr810/
│       ├── meshes/
│       │   ├── kassow_description/
│       │   │   └── meshes/
│       │   │       └── onrobot/
│       │   │           └── onrobot_assembly_gui.stl
│       │   └── kassow_kord_description/
│       │       └── kr810/
│       │           └── meshes/
│       │               └── collision/
│       │                   ├── a810_Base.stl
│       │                   ├── a810_Link2.stl
│       │                   ├── a810_Link3.stl
│       │                   ├── a810_Link4.stl
│       │                   ├── a810_Link5.stl
│       │                   ├── a810_Link6.stl
│       │                   ├── a810_Link7.stl
│       │                   └── a810_ToolIO.stl
│       ├── kr810_portable.urdf
│       ├── manifest.json
│       └── README.md
├── original_reference/
│   ├── GUI_original.py
│   ├── main_original.py
│   └── ros_node_original.py
├── resource/
│   └── kr810_gui
├── scripts/
│   └── check_project.sh
├── tests/
│   ├── __init__.py
│   ├── test_gui_architecture.py
│   ├── test_kord_realtime.py
│   ├── test_mqtt_protocol.py
│   ├── test_mqtt_transport.py
│   ├── test_mqtt_validation.py
│   ├── test_mqtt_wiring.py
│   ├── test_pick_place_task.py
│   ├── test_robot_contract.py
│   ├── test_robot_controllers.py
│   ├── test_ros_adapters.py
│   ├── test_settings.py
│   ├── test_taught_points.py
│   └── test_visualization_architecture.py
├── .env.example
├── .gitignore
├── AGENTS.md
├── main.py
├── package.xml
├── PHASE1_TEST_CHECKLIST.md
├── PHASE1_V5_HYBRID_MOTION.md
├── PHASE1_V7_BIDIRECTIONAL.md
├── PHASE2_MQTT_TEST.md
├── README.md
├── requirements.txt
├── run_phase1.sh
├── setup.cfg
├── setup.py
└── SOURCE_MANIFEST.md
```
