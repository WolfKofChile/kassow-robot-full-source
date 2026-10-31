# Configuration

## Ownership and precedence

```text
.env.local machine overrides
  -> process environment
    -> kr810_gui/settings source defaults
```

`run_phase1.sh` sources `.env.local` before starting Python. Direct `python3 main.py` startup uses the environment already supplied by the caller. `.env.local` is machine-specific, ignored by Git, and must never contain values intended for source control. `.env.example` is the safe template.

`kr810_gui/config.py` remains a compatibility re-export. New code should import the owning `settings/` module.

## MQTT

| Variable | Default |
|---|---|
| `KR810_MQTT_HOST` | `localhost` |
| `KR810_MQTT_PORT` | `1883` |
| `KR810_MQTT_USERNAME` | empty |
| `KR810_MQTT_PASSWORD` | empty |
| `KR810_MQTT_PREFIX` | `warehouse/robot` |
| `KR810_MQTT_EXPORT_TOPIC` | `kr810/process/export` |
| `KR810_MQTT_IMPORT_TOPIC` | `kr810/process/import` |
| `KR810_MQTT_SENSOR_TOPIC` | `esp32/sensor/status` |
| `KR810_MQTT_CONVEYOR_TOPIC` | `plc/conveyor/status` |
| `KR810_MQTT_ROBOT_STATUS_TOPIC` | `kr810/robot/status` |
| `KR810_MQTT_QOS` | `1` |
| `KR810_MQTT_READY_TIMEOUT_SEC` | `15` |
| `KR810_MQTT_ITEM_TIMEOUT_SEC` | `120` |
| `KR810_MQTT_CONVEYOR_TIMEOUT_SEC` | `15` |
| `KR810_MQTT_INTERLOCK_MAX_AGE_SEC` | `30` |
| `KR810_MQTT_INTERLOCK_FUTURE_TOLERANCE_SEC` | `5` |
| `KR810_MQTT_MASTER_TOPIC` | `MASTER` (default trigger/completion topic) |
| `KR810_MQTT_CONVOFF_TIMEOUT_SEC` | `120` (max wait for the trigger) |

The trigger/completion topic and payload are chosen in the GUI (tab *MQTT*) and stored in the MQTT flow file below; the values above are only the defaults.

Never place a real password in documentation, tests, or `.env.example`.

## KORD

| Variable | Default |
|---|---|
| `KR810_KORD_ROBOT_IP` | `192.168.38.1` |
| `KR810_KORD_ROBOT_PORT` | `7582` |
| `KR810_KORD_SESSION_ID` | `1` |

These select the direct realtime endpoint; they do not weaken the direct-KORD automated MoveJoint gate.

## Runtime paths

| Variable | Default |
|---|---|
| `KR810_PHASE1_POINTS_PATH` | `~/.config/kr810_control/phase1_points.json` |
| `KR810_MQTT_FLOW_CONFIG_PATH` | `~/.config/kr810_control/mqtt_flow.json` |

## Telemetry (measurement data, read-only recording)

| Variable | Default |
|---|---|
| `KR810_TELEMETRY_DIR` | `~/.local/share/kr810_control/telemetry` |
| `KR810_TELEMETRY_ENABLED` | `1` (`0`/`false`/`off` disables recording) |
| `KR810_TELEMETRY_SAMPLE_HZ` | `20` (realtime joint/TCP samples during a cycle) |

One JSONL file per cycle under `<dir>/<YYYY-MM-DD>/`. Recording never changes control behaviour.

## Offline backend

| Variable | Default |
|---|---|
| `KR810_OFFLINE_DIR` | `~/.local/share/kr810_control/offline` (sandbox for `python3 -m kr810_gui.offline`) |

The sandbox sets `KR810_PHASE1_POINTS_PATH`, `KR810_MQTT_FLOW_CONFIG_PATH`, `KR810_TELEMETRY_DIR` and `KR810_TELEMETRY_SANDBOX_DIR` inside that directory and seeds demo taught points. The real `~/.config/kr810_control` files are never touched.

The taught-point file is safety-critical machine data. Repository work and unit tests must not inspect, migrate, normalize, or write the real file. Tests construct repositories with temporary paths.

## Model and visualization

| Variable | Default |
|---|---|
| `KR810_ROBOT_DESCRIPTION` | empty; use deterministic discovery |
| `KR810_MODEL_PATH` | empty; no static-mesh override |
| `XDG_CACHE_HOME` | platform/user default, normally `~/.cache` |

The project-local portable model is preferred when present. If a development fallback must be prepared, it is written under `$XDG_CACHE_HOME/kr810_control/visualization/` and never into a ROS install tree.

Motion limits, HOME, gripper outputs/timing, ROS interface names, and UI render rates are source-controlled safety/behavior defaults under `settings/`; they are not machine override variables in the current architecture.

Safety-gate constants added in roadmap phase 1 (`settings/motion.py`, pending physical validation):

| Constant | Value | Meaning |
|---|---|---|
| `KORD_ARRIVAL_MAX_AGE_SEC` | 0.35 | max KORD sample age that counts as live for MoveJoint arrival |
| `KORD_LOSS_TIMEOUT_SEC` | 2.0 | continuous KORD loss after the service answered -> move fails |
| `JOG_DEADMAN_SEC` | 0.3 | jog stops without a GUI keep-alive for this long |
| `JOG_KEEPALIVE_MS` | 100 | GUI keep-alive period while a jog button is held |
| `START_POSE_TOLERANCE_DEG` | 3.0 | max joint error to HOME or the source approach for a cycle start |
