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
operator presses EXPORT (or IMPORT) and confirms   -> state WAIT_CONVOFF
  -> receive fresh, non-retained MASTER = CONVOFF   -> state ROBOT_TASK
  -> PickPlaceTask A -> B   (IMPORT: B -> A)
  -> success: app publishes MASTER = CONVON         -> state DONE
  -> failure / abort: no CONVON is published        -> state ERROR / ABORTED
```

Rules enforced by the application core (`application/core.py`):

- The trigger is only consumed while an EXPORT/IMPORT is armed and in `WAIT_CONVOFF`; otherwise it is ignored and logged.
- A retained trigger is rejected, so a stale broker value can never start motion after reconnect.
- Any other payload on the trigger topic (including the app's own completion echo) is ignored.
- APP ENABLE must still be on when the trigger arrives; preflight (SystemState, direct KORD, MoveJoint, MoveLinear, gripper services) runs before any motion.
- If no trigger arrives within `KR810_MQTT_CONVOFF_TIMEOUT_SEC` (default 120 s) the armed process fails.
- The completion message is published (non-retained) only after the robot task completed with physical arrival feedback. A fault or abort never publishes it.
- ABORT while the job is only waiting for its trigger ends the process in `ABORTED` (RESET required). RESET while waiting cancels the armed job, so a later trigger cannot start it.
- Arming EXPORT/IMPORT and starting the cycle both require the robot to be near HOME or the source approach pose (start-pose gate).
- Decisions are made by the explicit state machine `application/mqtt_workflow.py` (`IDLE → WAIT_CONVOFF → ROBOT_TASK → DONE | ERROR | ABORTED`).

Known limitations of this flow (accepted for the lab):

- The trigger carries no job ID or timestamp, so the app cannot reject a delayed (non-retained) message or identify its sender. Any client allowed to publish on the trigger topic can start an armed task. Restrict broker access (authentication/ACL) on shared networks.
- The trigger is a detection event, not physical proof that the conveyor has stopped.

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
