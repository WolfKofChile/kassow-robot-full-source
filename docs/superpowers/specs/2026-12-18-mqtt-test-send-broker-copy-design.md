# MQTT test send, broker address in the app, shorter UI copy — design

Date: 2026-12-18 · Status: approved by the operator ("ok", 2026-12-18)

## Intent

The operator tests the conveyor from the app instead of typing `mosquitto_pub` in a
terminal, changes the broker address without editing `.env.local` and restarting,
and wants less explanatory text on every tab.

## Goals

1. **Test send** (tab MQTT): topic + payload + "Gửi", quick-fill buttons `CONVON` /
   `CONVOFF` (the configured completion / trigger payloads), last 5 sends with result.
2. **Broker address** (tab MQTT): IP/host + port + "Kết nối"; saved, applied live
   (disconnect, connect to the new broker, resubscribe), survives restarts.
3. **Shorter copy** across the GUI, reviewed by the operator as an old → new table
   before any text is changed.

## Non-goals

- No MQTT username/password fields (the lab broker is anonymous; env vars stay).
- No retained publishing, no QoS choice, no subscribe/monitor window.
- No change to the EXPORT/IMPORT flow, gates or confirmations.

## Anti-goals (failure even if it works)

- A manual send that starts the robot: the app listens on `MASTER`, so a manual
  `MASTER = CONVOFF` while EXPORT/IMPORT is armed would start the steps without an
  object at the sensor.
- A manual `CONVON` interrupting a running process.
- Removing or weakening a safety sentence (E-STOP, APP ENABLE is not a safety enable,
  "may be holding an item") or a confirmation dialog.

## Rules

Test send

- Refused (UI disabled and refused again in the application core) while an
  EXPORT/IMPORT is armed or a robot task is running: `ProcessControl.busy()` (covers the
  start-up phase, the armed wait, a running task and another command owning the robot).
- Always non-retained, QoS from settings.
- Topic and payload use the route editor's validators (`mqtt/flow_config.py`): topic
  non-empty, no `+`/`#`, no spaces, no `$…`, not under the app's own prefix (`MQTT_PREFIX/…`);
  payload non-empty, single line, ≤ 128 characters (`MAX_PAYLOAD_LENGTH`).
- Refused when the broker is not connected (clear message, no queueing).
- Each send is logged in the app log (`MQTT test send: topic = payload → ok/failed`).
- Offline backend: publishes into the in-memory broker (the simulated conveyor reacts).

Broker address

- Host: IPv4 or hostname (letters, digits, `.`, `-`, ≤ 253 chars); port 1–65535.
- Stored in `~/.config/kr810_control/mqtt_broker.json` (runtime data, atomic write);
  when present and valid it overrides `KR810_MQTT_HOST/PORT`; a missing/corrupt file
  falls back to the environment value.
- "Kết nối" is refused under the same busy condition as the test send.
- Reconnect = stop the current client, set host/port, start again with the current
  subscriptions; status shows the address in use and connected/disconnected.
- Offline backend: the broker card stays "nội bộ (giả lập)" and is not editable.

Shorter copy

- Remove permanent instruction paragraphs inside cards (keep at most a short tooltip).
- Confirmation dialogs: keep every dialog, shorten the text to 1–2 lines.
- Keep safety sentences (may be shortened) and error messages that tell what to do.
- The calibration-check "method" box (thesis material) is collapsed by default, not deleted.
- Delivered first as an old → new table; text changes only after the operator approves it.

## Approaches considered

1. **(chosen)** Extend the MQTT tab + application core: test send and reconnect live in
   `RobotApplication` (same busy rules as the route editor), the panel only collects text.
   Keeps decisions in `application/` as `docs/ARCHITECTURE.md` requires.
2. Separate "Thử băng tải" dialog publishing through its own paho client: simpler UI
   but bypasses the busy gate and opens a second connection; rejected.
3. Only document `mosquitto_pub` commands: no work, but does not meet the request.

## Parts (for the builder)

- `mqtt/transport.py`: `reconfigure(host, port)` (stop → set → start).
- `runtime/mqtt_broker_config.py` (new) + path in `settings/runtime.py`; validation in
  `mqtt/` (pure function, unit-tested).
- `application/core.py`: `mqtt_test_publish(topic, payload)` and
  `set_mqtt_broker(host, port)`, both returning `(ok, message)`; status adds
  `mqtt_host`, `mqtt_port`. Startup uses the saved broker when valid.
- `ros_node.py` / `offline/backend.py`: expose the two calls (offline: test send only).
- `ui/mqtt_panel.py`: broker row (editable on the real backend), "Gửi MQTT thử" card,
  locked by `process_is_busy(status)` like the route editor.
- Tests: validation, repository fallback, busy refusal, prefix/wildcard refusal,
  offline backend send reaching the loopback broker, panel locking.
- Docs: `docs/MQTT_PROTOCOL.md`, `docs/CONFIGURATION.md`, `docs/EXPERIMENT_PLAN.md`
  (operator test: send CONVON/CONVOFF with the robot idle, watch the belt).

## Left to the builder

Exact widget layout, Vietnamese labels (short), log wording, how the last-5 list is drawn.
