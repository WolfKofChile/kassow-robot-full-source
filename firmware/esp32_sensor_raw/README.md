# ESP32 detect-only sensor firmware

The ESP32 only reports "an object has arrived at the sensor". It drives no output
(no valve, no piston, no conveyor relay).

```text
sensor clear -> object arrives (GPIO27 HIGH, debounced 100 ms)
  -> publish MASTER = CONVOFF once (non-retained)
  -> object must leave (GPIO27 LOW) before the next object is accepted
```

- No clear/`OFF` payload, no state published at boot, no replay after an MQTT reconnect.
- If MQTT is down at the detected edge, the event stays pending only while the object is
  still at the sensor; if it leaves first, the event is dropped.
- Boot with an object already in front of the sensor: nothing is published until it leaves.

## Whole cell flow

```text
conveyor runs -> object reaches the sensor -> ESP32: MASTER = CONVOFF
  -> conveyor controller stops the belt          (it listens to MASTER)
  -> robot app (armed EXPORT/IMPORT, waiting)    starts its step list
  -> ... steps ... HOME
  -> robot app: MASTER = CONVON
  -> conveyor controller runs the belt -> object leaves the sensor -> ESP32 re-arms
```

The ESP32 does not need to know when the robot process ends: the app publishes `CONVON`
itself after the last step (only on success; a fault or abort publishes nothing).
The belt does not stop instantly, so put a `Chờ` step (about 1-2 s) at the start of the
EXPORT/IMPORT list before the camera step.

## Wiring

```text
Honeycomb PSU (24 V, or 12 V matching the relay coil)
  +V ----+-------------------- sensor brown (+)
         |                     sensor blue  (0 V) ---- PSU 0 V
         +--- relay coil + ---
              relay coil - ---- sensor black (NPN output, sinks to 0 V on detect)
              (flyback diode across the coil if the relay module has none)

Relay contact (dry contact)
  COM  <--- 3V3   (ESP32 3V3 pin preferred; if from the second buck: exactly 3.3 V)
  NO   ---> GPIO27  --- 10 kΩ --- GND   (external pull-down, recommended)

Buck 1: PSU -> 5 V -> ESP32 5V/VIN
Grounds: PSU 0 V, both bucks and the ESP32 GND must be common.
```

GPIO27 is configured `INPUT_PULLDOWN`: with the relay open the pin reads LOW, with the
relay closed it reads HIGH (= object present). Never put more than 3.3 V on GPIO27.

## Configuration

`mqtt_config.h`: broker (`10.60.227.155:1883`, anonymous), sensor pin/level, polling,
debounce and the detection routes:

```cpp
static const MqttDetectionRoute MQTT_DETECTION_ROUTES[] = {
  {true, "MASTER", "CONVOFF", false},
};
```

Keep retain `false`: the robot app rejects a retained trigger.

`secrets.h` (not committed): Wi-Fi SSID and password only. Copy it from
`secrets.example.h`.

## Test without the robot

```bash
mosquitto_sub -h 10.60.227.155 -t MASTER -v
```

Put an object in front of the sensor: one `MASTER CONVOFF` line. Keep it there: nothing
more. Remove it and put it back: one more line. Serial monitor (115200) shows the same.
