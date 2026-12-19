// RavenScope RSSI node for ESP32 (ESP-WROOM-32).
//
// Joins the hub router's Wi-Fi and reports link signal strength 5 times a
// second as JSON on  lab/csi/<NODE_ID>/features :
//
//     {"rssi":-51.4,"peer":"hub","n":23}
//
// Instead of WiFi.RSSI() (one whole-dB value from the last beacon, which on
// many boards flickers by several dB), the radio listens to every frame on the
// channel and averages the RSSI of all frames from each transmitter over each
// 200 ms report: "n" is how many frames went into the average. To have plenty
// of frames, the node pings the router 20 times a second. Other nodes do the
// same, so each node also hears its neighbours, and a node-to-node link is
// reported as {"peer":"m:a1b2c3"} (the last 3 bytes of the other node's MAC;
// tools/serial_bridge.py renames it to the node's name).
//
// RavenScope's `mqtt` backend turns each (node, peer) pair into one link.
// Libraries: "PubSubClient" (Nick O'Leary). Board: "ESP32 Dev Module".
//
// CSI (REPORT_CSI 1, the default): the node also hands over the channel state
// of every frame it hears from the router or from another node, on
// lab/csi/<NODE_ID>/csi :
//
//     {"csi":"<base64>","peer":"hub","rssi":-48,"t":123456789,"fwi":0}
//
// "csi" is the 128-byte legacy-LTF buffer (64 subcarriers x imaginary, real
// int8); "t" is the radio's receive timestamp in microseconds, so the host can
// time frames exactly even when serial or MQTT delivers them in bursts; "fwi"
// is 1 when the driver marks the first 4 bytes invalid. Pings go out 50 times
// a second so there are ~50 frames/s per link, and each transmitter is capped
// at one frame per 15 ms. That is ~25 kB/s per node on serial, so the CSI
// build runs the serial port at 921600 baud (115200 without CSI).
// RavenScope's CSI stage (ravenscope/csi.py) turns this into through-wall
// motion, breathing and posture; see /vitals.
//
// Wi-Fi name and password go in secrets.h (copy secrets.example.h; git ignores
// secrets.h). With REPORT_SERIAL 1 the node skips MQTT and prints one JSON line
// per reading on USB serial instead, for tools/serial_bridge.py to forward,
// e.g. when the computer running the broker cannot join the hub's Wi-Fi.

#include <WiFi.h>
#include <PubSubClient.h>
#include <esp_wifi.h>
#include <esp_mac.h>
#include "ping/ping_sock.h"
#include "lwip/ip_addr.h"
#include "lwip/etharp.h"
#include "lwip/netif.h"
#include "lwip/tcpip.h"
#ifndef USE_HOME_WIFI
#define USE_HOME_WIFI 0
#endif
#if USE_HOME_WIFI
#include "secrets_home.h"   // a second network (e.g. testing at home); git ignores it
#else
#include "secrets.h"        // WIFI_SSID, WIFI_PASS of the lab hub router
#endif

// ---- edit these for each board -------------------------------------------
#ifndef REPORT_SERIAL
#define REPORT_SERIAL 0                      // 1 = print readings on USB serial, no MQTT
#endif
#ifndef REPORT_CSI
#define REPORT_CSI 1                         // 1 = also stream CSI frames
#endif
const char*    MQTT_HOST  = "192.168.1.10";  // lab server running Mosquitto
const uint16_t MQTT_PORT  = 1883;
const char*    MQTT_USER  = "";              // leave empty if the broker has no login
const char*    MQTT_PASS  = "";
#ifndef NODE_NAME
#define NODE_NAME "w1"                       // unique per board: w1 ... w8
#endif
const char*    NODE_ID    = NODE_NAME;       // or build with -DNODE_NAME=\"w2\"
const uint32_t PUBLISH_MS = 200;             // 5 readings per second
const uint32_t PING_MS    = REPORT_CSI ? 20 : 50;   // pings per second to the router: 50 / 20
const uint32_t SERIAL_BAUD = REPORT_CSI ? 921600 : 115200;
const uint32_t CSI_GAP_US = 15000;           // at most one CSI frame per transmitter per 15 ms
const int      MIN_FRAMES = 3;               // report a peer only with this many frames
// ---------------------------------------------------------------------------

WiFiClient   net;
PubSubClient mqtt(net);
char         topicFeatures[48];
char         topicStatus[48];
char         topicCsi[48];
uint32_t     lastPublish = 0, lastMacNote = 0;
uint8_t      hubMac[6];
uint8_t      hubSa[6];                // router's LAN-side source address, if different
volatile bool hubSaKnown = false;
esp_ping_handle_t pinger = nullptr;

// per-transmitter RSSI sums, filled from the Wi-Fi task
struct Acc { uint8_t mac[6]; int32_t sum; uint16_t n; bool used; };
const int MAX_TX = 12;
Acc acc[MAX_TX];
portMUX_TYPE accMux = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR onFrame(void* buf, wifi_promiscuous_pkt_type_t type) {
  if (type != WIFI_PKT_MGMT && type != WIFI_PKT_DATA) return;
  const wifi_promiscuous_pkt_t* p = (const wifi_promiscuous_pkt_t*)buf;
  if (p->rx_ctrl.sig_len < 24) return;
  const uint8_t* tx = p->payload + 10;                 // addr2 = transmitter
  int8_t rssi = p->rx_ctrl.rssi;
  // a data frame from the router whose source (addr3) differs from its Wi-Fi
  // address: remember it, since CSI reports the source address
  if (type == WIFI_PKT_DATA && (p->payload[1] & 0x03) == 0x02 && memcmp(tx, hubMac, 6) == 0
      && memcmp(p->payload + 16, hubMac, 6) != 0 && !hubSaKnown) {
    memcpy(hubSa, p->payload + 16, 6);
    hubSaKnown = true;
  }
  portENTER_CRITICAL_ISR(&accMux);
  int freeSlot = -1;
  for (int i = 0; i < MAX_TX; i++) {
    if (acc[i].used && memcmp(acc[i].mac, tx, 6) == 0) {
      acc[i].sum += rssi; acc[i].n++;
      portEXIT_CRITICAL_ISR(&accMux);
      return;
    }
    if (!acc[i].used && freeSlot < 0) freeSlot = i;
  }
  if (freeSlot >= 0) {
    memcpy(acc[freeSlot].mac, tx, 6);
    acc[freeSlot].sum = rssi; acc[freeSlot].n = 1; acc[freeSlot].used = true;
  }
  portEXIT_CRITICAL_ISR(&accMux);
}

// ---- CSI --------------------------------------------------------------------
struct CsiItem { uint8_t tail[3]; bool hub; int8_t rssi; uint8_t fwi; uint32_t t; int8_t buf[128]; };
QueueHandle_t csiQ = nullptr;
struct CsiLast { uint8_t mac[6]; uint32_t t; bool used; };
CsiLast csiLast[MAX_TX];                     // only touched from the Wi-Fi task
uint8_t ownOui[3];
uint32_t csiDropped = 0;

// Runs in the Wi-Fi task for every frame with CSI: keep it short, copy and queue.
void onCsi(void* ctx, wifi_csi_info_t* info) {
  if (!info || !info->buf || info->len < 128) return;
  bool hub = memcmp(info->mac, hubMac, 6) == 0 || (hubSaKnown && memcmp(info->mac, hubSa, 6) == 0);
  if (!hub && memcmp(info->mac, ownOui, 3) != 0) return;   // router, or another ESP32 node
  uint32_t t = info->rx_ctrl.timestamp;
  int slot = -1, freeSlot = -1;
  for (int i = 0; i < MAX_TX; i++) {
    if (csiLast[i].used && memcmp(csiLast[i].mac, info->mac, 6) == 0) { slot = i; break; }
    if (!csiLast[i].used && freeSlot < 0) freeSlot = i;
  }
  if (slot >= 0) {
    if (t - csiLast[slot].t < CSI_GAP_US) return;
  } else {
    if (freeSlot < 0) return;
    slot = freeSlot;
    memcpy(csiLast[slot].mac, info->mac, 6);
    csiLast[slot].used = true;
  }
  csiLast[slot].t = t;
  CsiItem it;
  memcpy(it.tail, info->mac + 3, 3);
  it.hub = hub;
  it.rssi = info->rx_ctrl.rssi;
  it.fwi = info->first_word_invalid ? 1 : 0;
  it.t = t;
  memcpy(it.buf, info->buf, 128);
  if (xQueueSend(csiQ, &it, 0) != pdTRUE) csiDropped++;
}

void startCsi() {
#if REPORT_CSI
  wifi_csi_config_t cc = {};
  cc.lltf_en = true;                 // 64 subcarriers of the legacy long training field
  cc.htltf_en = false;
  cc.stbc_htltf2_en = false;
  cc.ltf_merge_en = false;
  cc.channel_filter_en = false;      // keep neighbouring subcarriers independent
  cc.manu_scale = false;
  cc.shift = 0;
  esp_wifi_set_csi_config(&cc);
  esp_wifi_set_csi_rx_cb(&onCsi, nullptr);
  esp_wifi_set_csi(true);
#endif
}

static const char B64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
void base64(const uint8_t* in, int n, char* out) {
  int o = 0;
  for (int i = 0; i < n; i += 3) {
    uint32_t v = (uint32_t)in[i] << 16 | (i + 1 < n ? (uint32_t)in[i + 1] << 8 : 0) | (i + 2 < n ? in[i + 2] : 0);
    out[o++] = B64[(v >> 18) & 63];
    out[o++] = B64[(v >> 12) & 63];
    out[o++] = i + 1 < n ? B64[(v >> 6) & 63] : '=';
    out[o++] = i + 2 < n ? B64[v & 63] : '=';
  }
  out[o] = '\0';
}

void emitCsi(const char* msg) {
#if REPORT_SERIAL
  Serial.printf("%s %s\n", NODE_ID, msg);       // the bridge routes lines with "csi" to .../csi
#else
  mqtt.publish(topicCsi, msg);
#endif
}

void sendCsi() {
#if REPORT_CSI
  CsiItem it;
  char b64[176];
  char msg[256];
  for (int budget = 8; budget > 0 && xQueueReceive(csiQ, &it, 0) == pdTRUE; budget--) {
    base64((const uint8_t*)it.buf, 128, b64);
    if (it.hub)
      snprintf(msg, sizeof(msg), "{\"csi\":\"%s\",\"peer\":\"hub\",\"rssi\":%d,\"t\":%lu,\"fwi\":%u}",
               b64, it.rssi, (unsigned long)it.t, it.fwi);
    else
      snprintf(msg, sizeof(msg), "{\"csi\":\"%s\",\"peer\":\"m:%02x%02x%02x\",\"rssi\":%d,\"t\":%lu,\"fwi\":%u}",
               b64, it.tail[0], it.tail[1], it.tail[2], it.rssi, (unsigned long)it.t, it.fwi);
    emitCsi(msg);
  }
#endif
}
// -----------------------------------------------------------------------------

void startSniffing() {
  memcpy(hubMac, WiFi.BSSID(), 6);
  wifi_promiscuous_filter_t f = { .filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA };
  esp_wifi_set_promiscuous_filter(&f);
  esp_wifi_set_promiscuous_rx_cb(&onFrame);
  esp_wifi_set_promiscuous(true);                     // stays on the connected channel
}

volatile uint32_t pingOk = 0, pingLost = 0;
void onPingOk(esp_ping_handle_t h, void* arg) { pingOk++; }
void onPingLost(esp_ping_handle_t h, void* arg) { pingLost++; }

// ARP requests to the router: answered promptly by every router and never
// forwarded anywhere, unlike pings, which many home routers rate-limit to a
// few replies a second. Each reply is a frame from the router to measure.
ip4_addr_t gwArp;
uint32_t lastArp = 0;
void arpOnce(void*) {
  if (netif_default) etharp_request(netif_default, &gwArp);
}
void sendArp() {
  uint32_t now = millis();
  if (now - lastArp < PING_MS || WiFi.status() != WL_CONNECTED) return;
  lastArp = now;
  tcpip_callback(arpOnce, nullptr);          // lwIP calls must run in its own thread
}

void startPinging() {
  if (pinger) { esp_ping_stop(pinger); esp_ping_delete_session(pinger); pinger = nullptr; }
  IPAddress gw = WiFi.gatewayIP();
  IP4_ADDR(&gwArp, gw[0], gw[1], gw[2], gw[3]);
  esp_ping_config_t cfg = ESP_PING_DEFAULT_CONFIG();
  IP_ADDR4(&cfg.target_addr, gw[0], gw[1], gw[2], gw[3]);
  cfg.count = ESP_PING_COUNT_INFINITE;
  cfg.interval_ms = PING_MS;
  // esp_ping waits for each reply (or this timeout) before the next ping, so
  // a long timeout stalls the stream on every lost reply. A late reply still
  // arrives as a frame, which is all the RSSI/CSI sniffing needs.
  cfg.timeout_ms = PING_MS;
  cfg.data_size = 16;
  esp_ping_callbacks_t cbs = {};                      // replies are wanted as frames; count them
  cbs.on_ping_success = onPingOk;
  cbs.on_ping_timeout = onPingLost;
  if (esp_ping_new_session(&cfg, &cbs, &pinger) == ESP_OK) esp_ping_start(pinger);
}

void connectWifi() {
  esp_wifi_set_promiscuous(false);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);          // keep the radio awake so frames, and RSSI, stay steady
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("# joining Wi-Fi");
  while (WiFi.status() != WL_CONNECTED) { delay(250); Serial.print('.'); }
  Serial.printf("\n# joined, channel %d, rssi %d\n", WiFi.channel(), WiFi.RSSI());
  startSniffing();
  startCsi();
  startPinging();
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

void emit(const char* msg) {
#if REPORT_SERIAL
  Serial.printf("%s %s\n", NODE_ID, msg);       // e.g.  w1 {"rssi":-51.4,"peer":"hub","n":23}
#else
  mqtt.publish(topicFeatures, msg);
#endif
}

void report() {
  Acc snap[MAX_TX];
  portENTER_CRITICAL(&accMux);
  memcpy(snap, acc, sizeof(acc));
  memset(acc, 0, sizeof(acc));
  portEXIT_CRITICAL(&accMux);

  char msg[80];
  bool hubSeen = false;
  for (int i = 0; i < MAX_TX; i++) {
    if (!snap[i].used || snap[i].n < MIN_FRAMES) continue;
    float mean = (float)snap[i].sum / snap[i].n;
    if (memcmp(snap[i].mac, hubMac, 6) == 0) {
      snprintf(msg, sizeof(msg), "{\"rssi\":%.2f,\"peer\":\"hub\",\"n\":%u}", mean, snap[i].n);
      hubSeen = true;
    } else {
      // another transmitter on the channel (a neighbouring node, or any busy device)
      snprintf(msg, sizeof(msg), "{\"rssi\":%.2f,\"peer\":\"m:%02x%02x%02x\",\"n\":%u}",
               mean, snap[i].mac[3], snap[i].mac[4], snap[i].mac[5], snap[i].n);
    }
    emit(msg);
  }
  if (!hubSeen) {   // nothing sniffed from the router this period: fall back to the driver's value
    snprintf(msg, sizeof(msg), "{\"rssi\":%d,\"peer\":\"hub\",\"n\":0}", WiFi.RSSI());
    emit(msg);
  }
}

void setup() {
  Serial.setTxBufferSize(8192);                 // CSI lines come in bursts
  Serial.begin(SERIAL_BAUD);
  snprintf(topicFeatures, sizeof(topicFeatures), "lab/csi/%s/features", NODE_ID);
  snprintf(topicStatus,   sizeof(topicStatus),   "lab/csi/%s/status",   NODE_ID);
  snprintf(topicCsi,      sizeof(topicCsi),      "lab/csi/%s/csi",      NODE_ID);
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setKeepAlive(15);
  mqtt.setBufferSize(512);                      // a CSI message is ~240 bytes
  csiQ = xQueueCreate(32, sizeof(CsiItem));
  uint8_t m[6];
  esp_read_mac(m, ESP_MAC_WIFI_STA);            // valid before Wi-Fi starts
  memcpy(ownOui, m, 3);                         // other nodes share the vendor prefix
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) connectWifi();
#if !REPORT_SERIAL
  if (!mqtt.connected()) connectMqtt();
  mqtt.loop();
#endif

  sendCsi();
  sendArp();
  uint32_t now = millis();
  if (now - lastPublish >= PUBLISH_MS) {
    lastPublish = now;
    report();
  }
  if (now - lastMacNote >= 5000) {   // lets the bridge name node-to-node links
    lastMacNote = now;
    uint8_t m[6];
    WiFi.macAddress(m);
    Serial.printf("# mac %s m:%02x%02x%02x\n", NODE_ID, m[3], m[4], m[5]);
    Serial.printf("# ping replies %lu, lost %lu (last 5 s)\n", (unsigned long)pingOk, (unsigned long)pingLost);
    pingOk = pingLost = 0;
#if REPORT_CSI
    if (csiDropped) { Serial.printf("# csi queue full, dropped %lu frames\n", (unsigned long)csiDropped); csiDropped = 0; }
#endif
  }
}
