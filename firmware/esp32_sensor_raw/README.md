# ESP32 detect-only sensor firmware

This firmware publishes an event only for a new, debounced object detection. It
does not publish a clear/`OFF` payload, publish an initial state at boot, or
replay an already delivered detection after MQTT reconnect.

The stable edge sequence is:

```text
clear -> detected -> one publish per enabled route -> clear to re-arm
```

If MQTT is disconnected at the detected edge, the event remains pending only
while the debounced sensor state is still detected. Clearing the sensor cancels
that pending event.

## Configuration

Edit `mqtt_config.h` for the broker endpoint, GPIO polarity, polling/debounce,
and detection routes. The default route is non-retained:

```cpp
static const MqttDetectionRoute MQTT_DETECTION_ROUTES[] = {
  {true, "MASTER", "CONVOFF", false},
};
```

Change a route's payload by editing its third field. Disable a route by setting
its first field to `false`. Add another topic by appending another row:

```cpp
static const MqttDetectionRoute MQTT_DETECTION_ROUTES[] = {
  {true, "MASTER", "CONVOFF", false},
  {true, "factory/line1/detected", "ITEM", false},
};
```

Keep retain `false` unless the downstream protocol explicitly requires retained
events. The KR810 peripheral simulator rejects retained detections.

## Secrets and authentication

Copy `secrets.example.h` to `secrets.h` and enter the machine-local Wi-Fi and
optional MQTT credentials. `secrets.h` is intentionally ignored by Git.

Set this macro in `mqtt_config.h`:

```cpp
#define MQTT_USE_AUTH 0  // client ID only
#define MQTT_USE_AUTH 1  // client ID plus MQTT_USERNAME/MQTT_PASSWORD
```

With `MQTT_USE_AUTH=0`, the compiled branch does not reference the MQTT username
or password. Wi-Fi credentials are always read from `secrets.h`.

The firmware does not invent `job_id`, process starts, robot commands, or KR810
interlock JSON. `scripts/peripheral_simulator.py` owns that protocol adaptation.
The supplied lab configuration targets `10.60.200.200:1883`. Its default
`MQTT_USE_AUTH=0` branch connects with client ID only; enable authentication
only if the broker configuration requires it.
