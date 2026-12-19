#pragma once

// Copy this file to secrets.h and fill in the machine-local Wi-Fi values.
// Never commit secrets.h. The MQTT broker is anonymous (no username/password);
// its address lives in mqtt_config.h.
const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";
