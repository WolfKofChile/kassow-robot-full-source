#pragma once

// Copy this file to secrets.h and fill in the machine-local values.
// Never commit secrets.h.
const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";

// Used only when MQTT_USE_AUTH is 1 in mqtt_config.h.
const char* MQTT_USERNAME = "YOUR_MQTT_USERNAME";
const char* MQTT_PASSWORD = "YOUR_MQTT_PASSWORD";
