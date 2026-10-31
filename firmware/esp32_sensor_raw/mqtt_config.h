#pragma once

#include <Arduino.h>


// Network endpoint and sensor behavior are source-controlled configuration.
// Credentials remain exclusively in secrets.h.
static const char MQTT_BROKER_HOST[] = "10.60.200.200";
static const uint16_t MQTT_BROKER_PORT = 1883;

#ifndef MQTT_USE_AUTH
#define MQTT_USE_AUTH 0
#endif

#if (MQTT_USE_AUTH != 0) && (MQTT_USE_AUTH != 1)
#error "MQTT_USE_AUTH must be 0 or 1"
#endif

static const uint8_t SENSOR_PIN = 13;
static const int SENSOR_DETECTED_LEVEL = LOW;
static const unsigned long SENSOR_POLL_MS = 50UL;
static const unsigned long SENSOR_DEBOUNCE_MS = 100UL;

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
