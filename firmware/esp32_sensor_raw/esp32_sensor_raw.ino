#include <WiFi.h>
#include <PubSubClient.h>

#include "secrets.h"
#include "mqtt_config.h"


WiFiClient wifiClient;
PubSubClient mqttClient(wifiClient);

const unsigned long NETWORK_RETRY_MS = 3000UL;

unsigned long lastSensorPollMs = 0;
unsigned long sensorCandidateSinceMs = 0;
unsigned long lastWiFiAttemptMs = 0;
unsigned long lastMqttAttemptMs = 0;

int sensorCandidateState = HIGH;
int stableSensorState = HIGH;
bool sensorInitialized = false;
bool detectionArmed = false;
bool pendingDetection = false;
bool routePublished[MQTT_DETECTION_ROUTE_COUNT] = {false};
bool wifiAttempted = false;
bool mqttAttempted = false;
bool wifiConnectedWasReported = false;


bool sensorIsDetected(int sensorState)
{
  return sensorState == SENSOR_DETECTED_LEVEL;
}


void resetRoutePublicationState()
{
  for (size_t routeIndex = 0; routeIndex < MQTT_DETECTION_ROUTE_COUNT; ++routeIndex)
  {
    routePublished[routeIndex] = false;
  }
}


void initializeSensorState()
{
  int sensorState = digitalRead(SENSOR_PIN);
  sensorCandidateState = sensorState;
  stableSensorState = sensorState;
  sensorCandidateSinceMs = millis();
  sensorInitialized = true;

  // Boot establishes a baseline only. A boot-time detection is never published;
  // the sensor must become stably clear before a later object can be accepted.
  detectionArmed = !sensorIsDetected(sensorState);
  pendingDetection = false;
  resetRoutePublicationState();
}


void handleStableSensorChange(int sensorState)
{
  if (!sensorIsDetected(sensorState))
  {
    detectionArmed = true;
    if (pendingDetection)
    {
      Serial.println("Detection pending da huy vi cam bien da clear");
    }
    pendingDetection = false;
    return;
  }

  if (!detectionArmed)
  {
    return;
  }

  // One stable clear -> detected edge creates one delivery opportunity.
  detectionArmed = false;
  pendingDetection = true;
  resetRoutePublicationState();
  Serial.println("Phat hien vat moi sau debounce");
}


void pollSensor()
{
  unsigned long nowMs = millis();
  if (nowMs - lastSensorPollMs < SENSOR_POLL_MS)
  {
    return;
  }
  lastSensorPollMs = nowMs;

  int sensorState = digitalRead(SENSOR_PIN);
  if (!sensorInitialized)
  {
    initializeSensorState();
    return;
  }

  if (sensorState != sensorCandidateState)
  {
    sensorCandidateState = sensorState;
    sensorCandidateSinceMs = nowMs;
    return;
  }

  if (
    sensorCandidateState != stableSensorState
    && nowMs - sensorCandidateSinceMs >= SENSOR_DEBOUNCE_MS
  )
  {
    stableSensorState = sensorCandidateState;
    handleStableSensorChange(stableSensorState);
  }
}


void maintainWiFi()
{
  if (WiFi.status() == WL_CONNECTED)
  {
    if (!wifiConnectedWasReported)
    {
      wifiConnectedWasReported = true;
      Serial.println("Da ket noi Wi-Fi");
      Serial.print("ESP32 IP: ");
      Serial.println(WiFi.localIP());
    }
    return;
  }

  if (wifiConnectedWasReported)
  {
    wifiConnectedWasReported = false;
    Serial.println("Mat ket noi Wi-Fi");
  }

  unsigned long nowMs = millis();
  if (wifiAttempted && nowMs - lastWiFiAttemptMs < NETWORK_RETRY_MS)
  {
    return;
  }
  wifiAttempted = true;
  lastWiFiAttemptMs = nowMs;
  Serial.println("Dang thu ket noi lai Wi-Fi");
  WiFi.reconnect();
}


void maintainMQTT()
{
  if (WiFi.status() != WL_CONNECTED || mqttClient.connected())
  {
    return;
  }

  unsigned long nowMs = millis();
  if (mqttAttempted && nowMs - lastMqttAttemptMs < NETWORK_RETRY_MS)
  {
    return;
  }
  mqttAttempted = true;
  lastMqttAttemptMs = nowMs;

  String clientId = "ESP32-Sensor-";
  clientId += String((uint32_t)ESP.getEfuseMac(), HEX);
  Serial.print("Dang ket noi MQTT...");

  bool connected = false;
#if MQTT_USE_AUTH
  connected = mqttClient.connect(
    clientId.c_str(),
    MQTT_USERNAME,
    MQTT_PASSWORD
  );
#else
  connected = mqttClient.connect(clientId.c_str());
#endif

  if (connected)
  {
    Serial.println(" thanh cong");
  }
  else
  {
    Serial.print(" that bai, state = ");
    Serial.println(mqttClient.state());
  }
}


void publishPendingDetection()
{
  if (!pendingDetection || !mqttClient.connected())
  {
    return;
  }
  if (!sensorIsDetected(stableSensorState))
  {
    pendingDetection = false;
    return;
  }
  if (!sensorIsDetected(sensorCandidateState))
  {
    // Do not publish while a possible clear transition is being debounced.
    // A stable clear cancels pending; a bounce back to detected keeps it valid.
    return;
  }

  bool allEnabledRoutesPublished = true;
  for (size_t routeIndex = 0; routeIndex < MQTT_DETECTION_ROUTE_COUNT; ++routeIndex)
  {
    const MqttDetectionRoute& route = MQTT_DETECTION_ROUTES[routeIndex];
    if (!route.enabled || routePublished[routeIndex])
    {
      continue;
    }

    bool result = mqttClient.publish(route.topic, route.payload, route.retain);
    Serial.print("MQTT topic=");
    Serial.print(route.topic);
    Serial.print(" payload=");
    Serial.print(route.payload);
    Serial.print(" retain=");
    Serial.print(route.retain ? "true" : "false");
    Serial.print(" result=");
    Serial.println(result ? "success" : "failed");

    if (result)
    {
      routePublished[routeIndex] = true;
    }
    else
    {
      allEnabledRoutesPublished = false;
    }
  }

  pendingDetection = !allEnabledRoutesPublished;
}


void setup()
{
  Serial.begin(115200);
  delay(1000);

  pinMode(SENSOR_PIN, INPUT);
  initializeSensorState();

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  wifiAttempted = true;
  lastWiFiAttemptMs = millis();

  mqttClient.setServer(MQTT_BROKER_HOST, MQTT_BROKER_PORT);
}


void loop()
{
  // Sensor polling stays active while either network layer is disconnected.
  pollSensor();
  maintainWiFi();
  maintainMQTT();

  if (mqttClient.connected())
  {
    mqttClient.loop();
    publishPendingDetection();
  }
}
