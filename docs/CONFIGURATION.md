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

## XYZ joint-space step (S4)

| Variable | Default |
|---|---|
| `KR810_TOOL_OFFSET_MM` | unset: the "MoveJoint qua IK" XYZ mode stays locked |

Set it only to the tool offset (`x,y,z` in the flange frame, mm) reported by a **passing** `scripts/validate_kinematics.py` run with identity joint signs. Before every joint-space step the model TCP must still match the controller TCP within 1 mm, and after arrival the controller TCP must be within 2 mm of the target, otherwise the mode disables itself until restart. The other XYZ limits (pose age, singularity band, speed caps, jog speed) are source constants in `settings/motion.py`.

## Camera-centred pick (phase 1)

| Variable | Default |
|---|---|
| `KR810_CAMERA_PICK` | `0`: the "Camera gắp" tab and `camera_pick_to_grip()` are off |
| `KR810_CAMERA_PICK_SPEEDS` | `~/.config/kr810_control/camera_pick_speeds.json` (the operator's run speeds from the "Tốc độ" card of the "Camera gắp" tab: `joint_deg_s` 1–30, `linear_mm_s` 1–100, `descent_mm_s` 1–50, defaults 20 / 40 / 20; written atomically on every change; a bad value falls back to its default with a log line, never clamped. With a custom `KR810_CAMERA_PICK_CALIBRATION` path passed to the app in code (tests, offline) the file sits next to that calibration) |
| `KR810_CAMERA_PICK_CALIBRATION` | `~/.config/kr810_control/camera_pick.json` (runtime data; the app writes it only from the wizard's "Lưu hiệu chuẩn" / "Gripper đồng tâm — xác nhận", always after a `.bak-<time>` backup; the webserver camera app reads the same file) |
| `KR810_VISION_PYTHON` | `../webserver/.venv/bin/python` (vision venv with torch/ultralytics; never the ROS python) |
| `KR810_VISION_CODE_DIR` | `../webserver/code` (`grasp_predict.py`; the model is read from `../model`) |

Install a calibration (validated, an existing file is only replaced with `--force`, backup kept):
`python3 scripts/import_camera_pick_calibration.py ../webserver/robot_pick_calibration.json --background PHOTO.jpg`, where PHOTO was taken at the capture pose with the same camera (the background gate compares its top rows, default `--rows 0 105`, with every capture-pose measurement: > 3 px shift or match < 0.7 refuses the run).
The verify loop (CAM_4) puts the camera centre (middle of `image_size`, default 1280×720) over the disc and passes at ≤ 1 mm from it; the pick point is unchanged (`N + d`), spec `docs/superpowers/specs/2026-12-09-camera-centre-target-design.md`.
Disc-offset limits live in the calibration as `"limits_mm": {"x": 120, "y": 25}` (±) or as ranges `{"x": [-150, 30], "y": [-8, 25]}` when the reach is one-sided (hard caps 200 / 40 mm). Gates, speeds and timeouts are source constants in `kr810_gui/settings/camera_pick.py`
(spec: `docs/superpowers/specs/2026-12-08-camera-pick-design.md`).

In-app recalibration (tab "Camera gắp" → "Hiệu chỉnh workspace", spec `docs/superpowers/specs/2026-12-09-camera-pick-wizard-design.md`): optional new capture pose (tool ≤ 2° from vertical, one whole disc in view; then the scale must be measured), pick pose (gripper concentric at pick height), reference photo (lift → MoveJoint capture → 15 frames; the middle frame becomes the background photo), optional scale (per direction the longest of 40/30/20/10 mm that keeps the disc ≥ 90 px inside the image and passes the reach check at condition ≤ 27; 10 mm/s; residual ≤ 1.5 px, 0.2–0.6 mm/px, axes 80–100°), suggested limits (reach model along the run's own lines, condition ≤ 27, disc ≥ 90 px inside the image), save (adds `image_size` and `wizard.scale_moves_mm`). A saved calibration carries `"verified": false` (run button shows "CHƯA KIỂM CHỨNG") until one completed run with it and the operator's confirmation; a file without the field counts as verified.

## Runtime paths

| Variable | Default |
|---|---|
| `KR810_PHASE1_POINTS_PATH` | `~/.config/kr810_control/phase1_points.json` |
| `KR810_MQTT_FLOW_CONFIG_PATH` | `~/.config/kr810_control/mqtt_flow.json` |
| `KR810_MQTT_BROKER_CONFIG_PATH` | `~/.config/kr810_control/mqtt_broker.json`: broker `{"host", "port"}` saved from the MQTT tab; overrides `KR810_MQTT_HOST/PORT` when valid |
| `KR810_PROCESS_DIR` | `~/.config/kr810_control`: `processes/<list>.json` (deleted lists go to `processes/deleted/`), `tray.json`, `warehouse.json` (station, topic, wait, last cell; `process_codes.json` is only read once to migrate), `cell_state.json` (slot states, "may be holding"), `import_grip.json` (see below) |
| `KR810_CAMERA_PICK_MOLD_CALIBRATION` | `camera_pick_mold.json` next to the disc calibration. Its old `drop_clearance_mm` is still written but no longer used (spec 2026-12-16) |
| `KR810_CALIBRATION_CHECK_DIR` | `~/.local/share/kr810_control/calibration_checks`: one `<date>.jsonl` line per calibration check plus its photos. Checks never write a calibration |

`import_grip.json` (spec 2026-12-16 §5.3, written only by the operator's buttons):
`take_offset_mm` (Z lấy = slot Z + offset, |offset| ≤ 20, positive = the item hangs lower), `taught_slot`, `taught_at`,
`touch_z_mm` / `release_z_mm` (absolute Z in the mold for the tray grip), `drop_taught_with_offset_mm` and
`mold_grip_z_mm` (offset and mold grip Z in force when they were taught). IMPORT is refused until the offset and the
release Z are taught, and again when the offset or the mold calibration's grip Z changed since. EXPORT ignores the file.

A damaged file is reported and blocks the run; it is never repaired or overwritten silently. The old taught-point file is no longer read.

## Telemetry (measurement data, read-only recording)

| Variable | Default |
|---|---|
| `KR810_TELEMETRY_DIR` | `~/.local/share/kr810_control/telemetry` |
| `KR810_POSE_CAPTURE_DIR` | `~/.local/share/kr810_control/pose_capture` (Kinematics tab "Ghi tư thế"; input for `scripts/validate_kinematics.py`) |
| `KR810_TELEMETRY_ENABLED` | `1` (`0`/`false`/`off` disables recording) |
| `KR810_TELEMETRY_SAMPLE_HZ` | `20` (realtime joint/TCP samples during a cycle) |

One JSONL file per cycle under `<dir>/<YYYY-MM-DD>/`. Recording never changes control behaviour.

## Offline backend

| Variable | Default |
|---|---|
| `KR810_OFFLINE_DIR` | `~/.local/share/kr810_control/offline` (sandbox for `python3 -m kr810_gui.offline`) |

The sandbox sets `KR810_PHASE1_POINTS_PATH`, `KR810_MQTT_FLOW_CONFIG_PATH`, `KR810_TELEMETRY_DIR`, `KR810_TELEMETRY_SANDBOX_DIR`, `KR810_PROCESS_DIR` and `KR810_POSE_CAPTURE_DIR` inside that directory and seeds demo taught points. The real `~/.config/kr810_control` files are never touched.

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
