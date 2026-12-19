# MQTT protocol

## Configuration and ownership

Broker host, port, credentials, QoS, topic defaults, and timeouts are defined in `kr810_gui/settings/mqtt.py` and may be overridden through `.env.local` or the process environment. Paho networking is isolated in `mqtt/transport.py`. Payload vocabulary and helpers are in `mqtt/protocol.py`. The workflow state machine is `application/mqtt_workflow.py`; side effects are performed by `application/core.py`.

## Lab-standard flow: trigger / completion (default MASTER / CONVOFF / CONVON)

This is the flow implemented and used in the lab cell. The topic and payload of
both the trigger and the completion message are **operator-selectable** in the
GUI (tab *MQTT* → *Luồng tín hiệu*). The route is validated by
`mqtt/flow_config.py`, persisted by `runtime/mqtt_flow_config.py` to
`~/.config/kr810_control/mqtt_flow.json` (`KR810_MQTT_FLOW_CONFIG_PATH`) and
applied by `RobotApplication.set_mqtt_flow_config`, which resubscribes the trigger topic
immediately. A missing or invalid file falls back to the defaults below.

Route rules (rejected otherwise):

- exact topics only: no `+`/`#` wildcards, no `$` system topics, no spaces;
- topics must not use the application prefix `warehouse/robot/…`;
- payloads are non-empty single-line text (max 128 chars), compared trimmed and case-insensitively;
- if trigger and completion share a topic, their payloads must differ (otherwise the completion would re-trigger the robot);
- the route cannot be changed while EXPORT/IMPORT is armed or a robot task is running; an armed process keeps the route snapshot it started with.

Defaults:

| Purpose | Topic | Payload | Direction |
|---|---|---|---|
| Object detected, conveyor stopping (trigger) | `MASTER` (`KR810_MQTT_MASTER_TOPIC`) | `CONVOFF` (plain text) | ESP32 -> app |
| Robot task finished, resume conveyor (completion) | `MASTER` | `CONVON` (plain text) | app -> conveyor |

```text
operator confirms an EXPORT (or IMPORT) list       -> gripper opens (acknowledged)
  -> state WAIT_CONVOFF (default 180 s, 30-600 s in the GUI)
  -> app sends export, non-retained: the warehouse brings the tray out
     (mode "App gửi lệnh"; in "Kho tự gửi lệnh" it only waits and sends no warehouse command at all)
  -> receive fresh, non-retained MASTER = CONVOFF   -> state ROBOT_TASK
  -> the steps of the list
  -> success: app sends RFID, 0.5 s, import (tray back into the same cell), then CONVON -> state DONE
  -> failure / abort (in the list or while returning): no further command, no CONVON -> state ERROR / ABORTED
```

Warehouse commands (tab *MQTT* → *Kho*, `warehouse.json`; specs
`docs/superpowers/specs/2026-12-18-warehouse-cell-commands-design.md` (format) and
`2026-12-19-warehouse-return-tray-design.md` (when)). The operator picks the cell in the run
tab (Trái/Phải + number 1–99); station letter, station number, topic and sensor wait are set once. Cell =
letter + `L`/`R` + 2 digits, e.g. `GR70`. With station 7:

XUẤT HÀNG and NHẬP HÀNG send the same commands; only the robot's list differs (IMPORT drops an item into the empty
tray, EXPORT takes the item out of the full tray).

| When | Sent, in order | Meaning |
|---|---|---|
| Start (before CONVOFF) | `0720GR700000` | `0` command · `7` station · `2` export · `0` none · source `GR70` · destination `0000`: the tray comes out |
| End (every step finished) | `0000GR700000`, then `07100000GR70` 0.5 s later, then `CONVON` | RFID write of cell `GR70`; `1` import, source `0000`, destination `GR70`: the tray goes back through the RFID reader into the same cell |

No reply is awaited. ABORT/RESET between RFID and import stops the import and the CONVON (ABORTED); a failed
publish stops the run with "chưa trả khuôn về kho" (ERROR, no CONVON) and nothing is retried. A robot failure or
abort during the list sends no end command: the tray stays on the conveyor for the operator. Feedback from the AGV/warehouse (first character `1`, fourth `1` success / `2` error)
is not read yet. A generated command equal to a conveyor signal is refused. On first start the old
`process_codes.json` lends only its mode, topic and wait; its codes are ignored. A `CONVON` from someone else while the robot is working stops the
run before its next step. "Chạy ngay" publishes nothing. Remote `pick_place` / `pick_place_reverse` are refused.

Rules enforced by the application core (`application/core.py`):

- The trigger is only consumed while an EXPORT/IMPORT is armed and in `WAIT_CONVOFF`; otherwise it is ignored and logged.
- A retained trigger is rejected, so a stale broker value can never start motion after reconnect.
- Any other payload on the trigger topic (including the app's own completion echo) is ignored.
- APP ENABLE must still be on when the trigger arrives; preflight (SystemState, direct KORD, MoveJoint, MoveLinear, gripper services) runs before any motion.
- If no trigger arrives within the wait time the armed process fails.
- The completion message is published (non-retained) only after the robot task completed with physical arrival feedback. A fault or abort never publishes it.
- ABORT while the job is only waiting for its trigger ends the process in `ABORTED` (RESET required). RESET while waiting cancels the armed job, so a later trigger cannot start it.
- Arming EXPORT/IMPORT and starting the cycle both require the robot to be at HOME (start-pose gate, 3°).
- Decisions are made by the explicit state machine `application/mqtt_workflow.py` (`IDLE → WAIT_CONVOFF → ROBOT_TASK → DONE | ERROR | ABORTED`).

Known limitations of this flow (accepted for the lab):

- The trigger carries no job ID or timestamp, so the app cannot reject a delayed (non-retained) message or identify its sender. Any client allowed to publish on the trigger topic can start an armed task. Restrict broker access (authentication/ACL) on shared networks.
- The trigger is a detection event, not physical proof that the conveyor has stopped.

## Broker address and test send (MQTT tab, spec 2026-12-18)

- **Broker**: the operator types IP/host + port and presses "Kết nối" (confirmed). The address is validated
  (IPv4 or hostname, port 1-65535), saved to `~/.config/kr810_control/mqtt_broker.json` (overrides
  `KR810_MQTT_HOST/PORT`; a corrupt file falls back to them with a warning) and applied live: the client is
  stopped and connects asynchronously to the new address with the same subscriptions. Offline: not editable.
- **Test send** ("Gửi MQTT thử", for trying the conveyor): topic + payload, quick-fill with the route's completion /
  trigger payloads, last 5 sends with ✓/✗. Always non-retained; topic/payload use the route validators (no `+`/`#`,
  not under `KR810_MQTT_PREFIX/`, payload ≤ 128 chars). Logged as `MQTT test send: topic = payload → ok|failed`.
- Both are refused while a run is starting, armed or running (`ProcessControl.busy()`), so a manual `CONVOFF`
  can never start an armed EXPORT/IMPORT and a manual `CONVON` can never interrupt one. With the robot idle a
  manual `CONVOFF` is ignored by the app (no armed run) and only reaches the conveyor.

## Status and manual command topics

| Purpose | Topic |
|---|---|
| Legacy/manual commands (input) | `warehouse/robot/command` (`KR810_MQTT_PREFIX`) |
| Application status (retained; on change + 1 Hz heartbeat) | `warehouse/robot/status` |
| Task completed / fault | `warehouse/robot/completed`, `warehouse/robot/fault` |

Manual commands other than `status` and `abort` require the GUI "remote commands" checkbox.

## JSON interlock chain (not wired)

`mqtt/validation.py`, `mqtt/protocol.py`, and the peripheral simulator (`simulation/`) still contain a stricter JSON interlock design:

```text
export_start -> export_ready -> item_at_station -> conveyor_stopped
  -> robot A -> B -> robot_done -> export_done
```

with required `event`, `process`, `job_id`, `source`, `timestamp`, freshness, duplicate, and retained checks. The current application does **not** subscribe to the process/sensor/conveyor topics and does not publish `export_start`/`export_done`, so this chain and the peripheral simulator are inactive. Do not run the simulator in live mode together with the application: it waits for an `export_start` that the application never sends.

## Retained-message policy

Process/interlock publications use `retain=false`. Retained input can never release an interlock.

Never publish test `CONVOFF` messages against a live cell as part of repository testing.
