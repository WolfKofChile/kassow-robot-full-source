# Peripheral simulator: lab CONVOFF/CONVON flow

This adapter keeps the KR810 arm, ESP32, and sensor physical. It replaces the
missing conveyor-controller acknowledgement for the current lab test:

1. The ESP32 publishes one fresh, non-retained `CONVOFF` on `MASTER` when a
   new object is detected.
2. The adapter converts that event to the job-specific
   `item_at_station` JSON interlock.
3. Because no PLC stop acknowledgement exists, the adapter waits the configured
   delay and then emits job-specific `conveyor_stopped`.
4. After the KR810 application reports successful physical completion, the
   adapter publishes plain-text `CONVON` on `MASTER`.

The application still publishes its internal `export_done` or `import_done`.
That message is required to close the application state machine; the adapter
translates it to the external `CONVON` command. A fault, abort, stale event,
wrong job, or completion received before the simulated stop never produces
`CONVON`.

## Lab configuration

The supplied example uses:

| Setting | Value |
|---|---|
| Broker | `10.60.200.200:1883` |
| ESP32 detection input | topic `MASTER`, payload `CONVOFF` |
| Detection retain | `false` |
| Robot sensor interlock | `sim/esp32/sensor/interlock` |
| Robot conveyor interlock | `sim/plc/conveyor/status` |
| Conveyor resume output | topic `MASTER`, payload `CONVON` |
| MQTT authentication | omitted by default |

The KR810 application's machine-local `.env.local` must point to the same
broker and consume only the normalized JSON topics:

```bash
KR810_MQTT_HOST=10.60.200.200
KR810_MQTT_PORT=1883
KR810_MQTT_SENSOR_TOPIC=sim/esp32/sensor/interlock
KR810_MQTT_CONVEYOR_TOPIC=sim/plc/conveyor/status
```

Do not commit `.env.local`. Simulator settings are documented in
`.env.simulator.example`.

## Observe-only check

Observe-only is the default. It subscribes to the broker and prints
`WOULD_PUBLISH`, but it does not publish any interlock or `CONVON`:

```bash
python3 scripts/peripheral_simulator.py \
  --host 10.60.200.200 \
  --port 1883 \
  --raw-sensor-topic MASTER \
  --sensor-trigger-mode detect-only \
  --detected-payload CONVOFF \
  --conveyor-command-topic MASTER \
  --conveyor-resume-payload CONVON \
  --observe-test-process export
```

Expected detection output includes:

```text
IN_MEMORY_TEST_JOB EXP_...; waiting for real ESP32 payload CONVOFF
OBSERVED_RAW_SENSOR payload='CONVOFF' retained=0
WOULD_PUBLISH sim/esp32/sensor/interlock {..."event":"item_at_station"...}
WOULD_PUBLISH sim/plc/conveyor/status {..."event":"conveyor_stopped"...}
```

The in-memory test has no real robot completion, so it intentionally does not
produce `CONVON`. The offline unit tests cover the completion-to-`CONVON`
translation.

## Live hybrid run

Live output can release the robot motion interlock and later restart the
conveyor. It requires both explicit options:

```bash
python3 scripts/peripheral_simulator.py \
  --host 10.60.200.200 \
  --port 1883 \
  --raw-sensor-topic MASTER \
  --sensor-trigger-mode detect-only \
  --detected-payload CONVOFF \
  --conveyor-command-topic MASTER \
  --conveyor-resume-payload CONVON \
  --publish-interlocks \
  --confirm-live-interlock I_UNDERSTAND_THIS_CAN_MOVE_THE_ROBOT
```

Then start the KR810 application and select its MQTT EXPORT or IMPORT workflow.
The resulting sequence is:

```text
KR810 export_start/import_start
  -> adapter publishes export_ready/import_ready
  -> fresh MASTER/CONVOFF
  -> adapter publishes item_at_station
  -> wait KR810_SIM_CONVEYOR_DELAY_SEC
  -> adapter publishes conveyor_stopped
  -> KR810 performs the physical task
  -> application publishes export_done/import_done
  -> adapter publishes plain MASTER/CONVON
```

## Configurable fields

Every lab-specific value can be changed either by CLI option or environment
variable:

| Purpose | CLI option | Environment variable |
|---|---|---|
| Broker host | `--host` | `KR810_MQTT_HOST` |
| Broker port | `--port` | `KR810_MQTT_PORT` |
| Detection topic | `--raw-sensor-topic` | `KR810_SIM_RAW_SENSOR_TOPIC` |
| Trigger protocol | `--sensor-trigger-mode` | `KR810_SIM_SENSOR_TRIGGER_MODE` |
| Detection payload | `--detected-payload` | `KR810_SIM_DETECTED_PAYLOAD` |
| Assumed stop delay | `--conveyor-delay-sec` | `KR810_SIM_CONVEYOR_DELAY_SEC` |
| Resume topic | `--conveyor-command-topic` | `KR810_SIM_CONVEYOR_COMMAND_TOPIC` |
| Resume payload | `--conveyor-resume-payload` | `KR810_SIM_CONVEYOR_RESUME_PAYLOAD` |
| Optional user | `--username` | `KR810_MQTT_USERNAME` |
| Optional password | `--password` | `KR810_MQTT_PASSWORD` |

If the broker does not require authentication, leave username and password
unset. If it does, supply both through the ignored local environment rather
than source control.

## Safety boundary

`CONVOFF` proves only that the command/detection message reached MQTT. It does
not prove the belt physically stopped. The configured delay is an assumption,
not a safety-rated stop verification. Commission the delay with the real belt,
keep hardware interlocks and emergency stops active, reduce Master Speed, clear
the cell, and have an authorized operator present before live use.

The adapter never publishes a process start, ROS/KORD command, gripper command,
or legacy `warehouse/robot/command`. Retained detections, duplicate
detections, malformed process JSON, wrong jobs, stale timestamps, faults, and
aborts fail closed.
