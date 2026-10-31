# Phase 2 MQTT orchestration test

This build keeps the Phase-1 hybrid robot motion unchanged and adds a testable
MQTT process layer. Camera/perception is still out of scope.

## Topic map

- `kr810/process/export` — app publishes `export_start`, `export_done`, faults/abort.
- `kr810/process/import` — app publishes `import_start`, `import_done`, faults/abort.
- `esp32/sensor/status` — app subscribes for `export_ready` / `import_ready` and `item_at_station`.
- `plc/conveyor/status` — app subscribes for `conveyor_stopped`.
- `kr810/robot/status` — app publishes `robot_done` for observation.

All topics can be overridden with `KR810_MQTT_*` environment variables. The app
publishes process JSON with `event`, `process`, `job_id`, `source`, and
`timestamp`, always with `retain=false`.

Messages that advance an automatic interlock must be non-retained JSON objects
with all five fields. Their canonical `event`, `process`, exact current `job_id`,
fresh `timestamp`, source topic, and current workflow state must all match.
Malformed, stale, duplicate, cross-process, and out-of-order messages are
rejected. Plain strings and legacy aliases may not advance an automatic flow.

## EXPORT

`MQTT EXPORT A -> B` performs:

1. App publishes `export_start`.
2. Wait `export_ready`.
3. Wait `item_at_station`.
4. Wait `conveyor_stopped`.
5. Run the existing A -> B hybrid robot task.
6. When the robot physically completes HOME, publish `robot_done`, then `export_done`.

## IMPORT

`MQTT IMPORT B -> A` is symmetric:

1. App publishes `import_start`.
2. Wait `import_ready`.
3. Wait `item_at_station`.
4. Wait `conveyor_stopped`.
5. Run the existing B -> A hybrid robot task.
6. Publish `robot_done`, then `import_done`.

## Manual broker simulation

Use `mosquitto_pub` to emulate ESP32/PLC while testing. See README for exact
commands. Never send `conveyor_stopped` unless the real cell is physically safe
for robot motion.
