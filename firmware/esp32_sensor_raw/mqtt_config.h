#pragma once

#include <Arduino.h>


// ============================================================
// MQTT SERVER (broker anonymous: no username / password)
// ============================================================

static const char MQTT_BROKER_HOST[] = "10.60.227.155";
static const uint16_t MQTT_BROKER_PORT = 1883;


// ============================================================
// SENSOR
//
// NPN sensor -> relay coil. Relay NO contact switches 3V3 into GPIO27.
// Object present -> relay closed -> GPIO27 = HIGH.
// Relay open -> the pin would float, so the internal pull-down holds it LOW
// (an external 10k resistor GPIO27 -> GND is recommended as well).
// ============================================================

static const uint8_t SENSOR_PIN = 27;
static const uint8_t SENSOR_PIN_MODE = INPUT_PULLDOWN;

// Sensor HIGH = detected
static const int SENSOR_DETECTED_LEVEL = HIGH;

static const unsigned long SENSOR_POLL_MS = 50UL;
static const unsigned long SENSOR_DEBOUNCE_MS = 100UL;


// ============================================================
// MQTT SENSOR DETECTION ROUTES
// ============================================================

struct MqttDetectionRoute
{
  bool enabled;
  const char* topic;
  const char* payload;
  bool retain;
};


static const MqttDetectionRoute MQTT_DETECTION_ROUTES[] = {
  {true, "MASTER", "CONVOFF", false},
};


static const size_t MQTT_DETECTION_ROUTE_COUNT =
  sizeof(MQTT_DETECTION_ROUTES) / sizeof(MQTT_DETECTION_ROUTES[0]);


static_assert(
  MQTT_DETECTION_ROUTE_COUNT > 0,
  "MQTT_DETECTION_ROUTES must contain at least one route"
);
