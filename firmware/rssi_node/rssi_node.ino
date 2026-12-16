// RavenScope RSSI node for ESP32 (ESP-WROOM-32).
//
// Joins the hub router's Wi-Fi and publishes the signal strength of that link
// 5 times a second as JSON on  lab/csi/<NODE_ID>/features :
//
//     {"rssi":-51,"peer":"hub"}
//
// RavenScope's `mqtt` backend turns each node into one link.
// Libraries: "PubSubClient" (Nick O'Leary). Board: "ESP32 Dev Module".

#include <WiFi.h>
#include <PubSubClient.h>

// ---- edit these for each board -------------------------------------------
const char*    WIFI_SSID  = "lab-sense";     // the hub router's dedicated SSID
const char*    WIFI_PASS  = "change-me";
const char*    MQTT_HOST  = "192.168.1.10";  // lab server running Mosquitto
const uint16_t MQTT_PORT  = 1883;
const char*    MQTT_USER  = "";              // leave empty if the broker has no login
const char*    MQTT_PASS  = "";
const char*    NODE_ID    = "w1";            // unique per board: w1 ... w8
const uint32_t PUBLISH_MS = 200;             // 5 readings per second
// ---------------------------------------------------------------------------

WiFiClient   net;
PubSubClient mqtt(net);
char         topicFeatures[48];
char         topicStatus[48];
uint32_t     lastPublish = 0;

void connectWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);          // keep the radio awake so frames, and RSSI, stay steady
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  while (WiFi.status() != WL_CONNECTED) delay(250);
}

void connectMqtt() {
  while (!mqtt.connected()) {
    bool ok = (MQTT_USER[0] != '\0')
      ? mqtt.connect(NODE_ID, MQTT_USER, MQTT_PASS, topicStatus, 1, true, "offline")
      : mqtt.connect(NODE_ID, nullptr, nullptr, topicStatus, 1, true, "offline");
    if (ok) mqtt.publish(topicStatus, "online", true);   // retained; "offline" is the last will
    else delay(1000);
  }
}

void setup() {
  Serial.begin(115200);
  snprintf(topicFeatures, sizeof(topicFeatures), "lab/csi/%s/features", NODE_ID);
  snprintf(topicStatus,   sizeof(topicStatus),   "lab/csi/%s/status",   NODE_ID);
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setKeepAlive(15);
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) connectWifi();
  if (!mqtt.connected()) connectMqtt();
  mqtt.loop();

  uint32_t now = millis();
  if (now - lastPublish >= PUBLISH_MS) {
    lastPublish = now;
    char msg[48];
    snprintf(msg, sizeof(msg), "{\"rssi\":%d,\"peer\":\"hub\"}", WiFi.RSSI());
    mqtt.publish(topicFeatures, msg);
  }
}
