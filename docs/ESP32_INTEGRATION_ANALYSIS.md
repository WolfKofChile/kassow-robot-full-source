# ESP32 integration analysis

## Current uploaded firmware

The reviewed detect-only firmware uses:

- broker `10.60.227.155:1883` (anonymous);
- GPIO27 with active level `HIGH` (NPN sensor -> relay NO switches 3V3 in), `INPUT_PULLDOWN`;
- debounce of 100 ms;
- a non-retained route `MASTER` / `CONVOFF`;
- no initial publication at boot and no `OFF` publication;
- one successful publication per new clear-to-detected object;
- no MQTT authentication (client ID only) and no outputs (the valve/piston relay was removed 2026-12-18).

A detection pending during disconnection is delivered after reconnect only
while the debounced sensor remains detected. A stable clear cancels it.

## Protocol adaptation

The KR810 workflow cannot consume plain `CONVOFF` directly. It requires
non-retained JSON with an exact event, process, active job ID, source, and fresh
timestamp. It also requires ready, item, and conveyor-stopped stages.

The peripheral simulator therefore:

1. observes an application-owned export/import start;
2. emits the matching ready JSON;
3. accepts one fresh non-retained `MASTER` / `CONVOFF`;
4. emits `item_at_station` for the active job;
5. waits a configured delay and emits `conveyor_stopped`;
6. observes the application's successful `export_done/import_done`;
7. emits plain `MASTER` / `CONVON` to resume the conveyor.

Internal process done is deliberately preserved. Replacing it inside the
application would leave its job state machine incomplete.

## Fail-closed behavior

The adapter does not emit `CONVON` for fault, abort, wrong process/job, stale
or retained completion, or completion received before both item and simulated
conveyor-stop stages. It emits at most one resume command for a job.

A `CONVOFF` message is not physical feedback that the conveyor has stopped.
The delay-based `conveyor_stopped` interlock is a lab simulation assumption
and must not be treated as a safety-rated stop check.

## Verification scope

Unit and integration-style state-machine tests run offline. They verify the
detect-only contract, duplicate/retained rejection, successful completion
translation, and failure paths without opening a broker connection or calling
ROS, KORD, motion, or gripper APIs. The firmware is statically checked in both
authentication branches; actual ESP32-core compilation and upload remain an
operator action.
