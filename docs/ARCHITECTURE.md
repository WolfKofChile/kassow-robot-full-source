# Architecture

## Dependency direction

```text
GUI / Qt
  |
  v
Application and workflow (RosNode)
  |-- MQTT protocol, validation, and transport
  |-- taught-point repository
  `-- PickPlaceTask
        |-- MotionController
        |     |-- ROS motion-service adapter
        |     `-- direct KORD realtime adapter
        `-- GripperController
              `-- ROS digital-I/O service

Realtime state -----------------------> GUI status/joints
        `------------------------------> Visualization viewer
```

Visualization is a presentation path. It consumes normalized joint updates but cannot make workflow, motion, gripper, MQTT, or taught-point decisions.

## Module responsibilities

- `settings/`: source defaults and environment-backed machine settings, grouped by subsystem. `config.py` is the compatibility re-export.
- `mqtt/`: `flow_config.py` owns the operator-selectable trigger/completion route and its safety validation; `protocol.py` owns payload vocabulary and construction/parsing; `validation.py` owns strict interlock acceptance; `transport.py` owns the Paho connection lifecycle and raw topic/payload delivery.
- `runtime/`: MQTT route persistence (`mqtt_flow_config.py`), taught-point path resolution, JSON compatibility, explicit load/save/update, and pure station/approach geometry validation.
- `ros/`: ROS service request construction/clients and normalized ROS state subscriptions. It has no workflow policy.
- `kord/`: native helper lifecycle, stdout parsing, direct realtime joints/master speed, freshness, and direct-source availability. ROS fallback is not direct KORD.
- `robot/`: application-facing motion and gripper controllers. Motion combines ROS service handling with physical feedback; gripper owns the existing digital-output pulse behavior.
- `tasks/`: direction-independent A-to-B/B-to-A sequencing over supplied, validated points and robot controller interfaces. It does not publish MQTT or touch Qt/filesystems.
- `application/`: application helpers such as remote-command delegation. Workflow coordination remains in `RosNode` for this architecture.
- `ui/`: Qt main window and focused components: `theme.py` (dark theme tokens, style sheet, widget helpers), `status_panel.py` (status column + the single `render_status`), `process_controls.py` (tab *Vận hành*), `mqtt_panel.py` (tab *MQTT*), `teach_controls.py` (teach dialog). Cross-thread updates enter widgets through Qt signals.
- `visualization/`: asset discovery/cache preparation, Xacro/URDF model loading and transforms, and VTK rendering. `model_viewer.py` is the compatibility re-export.

## Compatibility surfaces

`kr810_gui/config.py`, `kr810_gui/gui.py`, and `kr810_gui/model_viewer.py` intentionally remain lightweight compatibility modules. RosNode also retains narrow wrappers used by existing GUI, tests, and earlier callers while delegating implementation to the extracted adapters/controllers.

## Realtime and motion completion

Direct KORD is the required automated MoveJoint feedback source. ROS `/joint_states` may support display fallback but cannot satisfy that gate. A successful ROS service response alone never completes a motion. Completion requires both service handling and fresh physical arrival feedback, subject to the existing tolerances, stable-sample counts, and watchdogs.

## Runtime and presentation isolation

Taught points are external runtime cell data, not package assets. The GUI requests repository operations and does not construct their path or parse JSON. Visualization reads the existing project-local portable model first and generates a fallback only in the user cache. It does not write ROS install directories during normal startup.

## Actual project tree

```text
.
|-- AGENTS.md
|-- README.md
|-- docs/
|   |-- ARCHITECTURE.md
|   |-- CONFIGURATION.md
|   |-- MQTT_PROTOCOL.md
|   |-- ROBOT_TASK.md
|   `-- legacy_v2_v4/
|-- kr810_gui/
|   |-- application/
|   |-- kord/
|   |-- mqtt/
|   |-- native/
|   |-- robot/
|   |-- ros/
|   |-- runtime/
|   |-- settings/
|   |-- tasks/
|   |-- ui/
|   |-- visualization/
|   |-- config.py
|   |-- gui.py
|   |-- main.py
|   |-- model_viewer.py
|   `-- ros_node.py
|-- launch/
|-- models/kr810/
|-- original_reference/
|-- resource/
|-- scripts/
|-- tests/
|-- main.py
|-- package.xml
|-- setup.cfg
`-- setup.py
```
