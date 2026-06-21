#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <PubSubClient.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <time.h>
#include <ctype.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_system.h"

// ============================================================
// TUNABLES
// ============================================================
#define MAX_TARGET_MACS         8
#define MAC_STR_LEN             13     // 12 hex chars + null
#define MAX_RAW_HEX_LEN         63     // 31 bytes payload -> 62 hex chars + null
#define QUEUE_LENGTH             40    // packets buffered between BLE task and MQTT
#define BLE_SCAN_SECONDS          5
#define BLE_SCAN_REST_MS        200    // pause between scan windows
#define WIFI_RECONNECT_MS     10000    // retry interval for a dropped WiFi link
#define MQTT_RECONNECT_MS      5000    // retry interval for a dropped MQTT link
#define HEAP_CHECK_MS          30000   // how often to log / evaluate free heap
#define HEAP_CRITICAL_BYTES    20000   // self-reboot if free heap falls below this
#define PREVENTIVE_REBOOT_HOURS   0    // 0 = disabled. e.g. 24 for a nightly safety reboot

// ============================================================
// GLOBAL STATE
// ============================================================
WebServer server(80);
Preferences preferences;
WiFiClient espClient;
PubSubClient mqttClient(espClient);
BLEScan* pBLEScan = nullptr;

struct Config {
  char mqtt_server[64];
  uint16_t mqtt_port;
  char mqtt_user[32];
  char mqtt_pass[32];
  char mqtt_topic[64];
  uint8_t mqtt_qos;
  bool mqtt_retain;
  char target_macs[MAX_TARGET_MACS][MAC_STR_LEN];
  uint8_t target_mac_count;
} config;

char g_ssid[33];
char g_pass[65];

struct SensorPacket {
  char mac[MAC_STR_LEN];
  int8_t rssi;
  char rawData[MAX_RAW_HEX_LEN];
  char timestamp[26]; // "1970-01-01T00:00:00.000Z\0"
};

QueueHandle_t sensorQueue;
volatile uint32_t g_droppedPackets = 0;
volatile uint32_t g_publishedPackets = 0;
volatile unsigned long g_lastPublishMs = 0;

unsigned long g_lastWifiAttempt = 0;
unsigned long g_lastMqttAttempt = 0;
unsigned long g_lastHeapCheck = 0;
unsigned long g_bootMs = 0;
bool g_configMode = false;

// ============================================================
// HELPERS (no Arduino String anywhere in here - this is the
// code path that runs thousands of times an hour, so every
// allocation here is what was slowly fragmenting the heap)
// ============================================================
void macBytesToStr(const uint8_t* addr, char* out) {
  snprintf(out, MAC_STR_LEN, "%02X%02X%02X%02X%02X%02X",
           addr[0], addr[1], addr[2], addr[3], addr[4], addr[5]);
}

void bytesToHexStr(const uint8_t* data, size_t len, char* out, size_t outSize) {
  size_t maxBytes = (outSize - 1) / 2;
  if (len > maxBytes) len = maxBytes;
  for (size_t i = 0; i < len; i++) {
    snprintf(out + (i * 2), 3, "%02X", data[i]);
  }
  out[len * 2] = '\0';
}

void getIso8601Time(char* out, size_t outSize) {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 10)) {
    snprintf(out, outSize, "1970-01-01T00:00:00.000Z");
    return;
  }
  strftime(out, outSize, "%Y-%m-%dT%H:%M:%S.000Z", &timeinfo);
}

bool macMatchesFilter(const char* mac) {
  if (config.target_mac_count == 0) return true; // empty filter = accept all
  for (uint8_t i = 0; i < config.target_mac_count; i++) {
    if (strcmp(config.target_macs[i], mac) == 0) return true;
  }
  return false;
}

// Parses a comma separated MAC list from the web form into config.target_macs[]
void parseTargetMacs(const char* input) {
  config.target_mac_count = 0;
  char buf[160];
  strncpy(buf, input, sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = '\0';

  char* token = strtok(buf, ",");
  while (token != nullptr && config.target_mac_count < MAX_TARGET_MACS) {
    while (*token == ' ') token++;
    char clean[MAC_STR_LEN] = {0};
    uint8_t ci = 0;
    for (uint8_t i = 0; token[i] != '\0' && ci < MAC_STR_LEN - 1; i++) {
      char c = toupper((unsigned char)token[i]);
      if (isxdigit((unsigned char)c)) clean[ci++] = c;
    }
    clean[ci] = '\0';
    if (ci == 12) {
      strncpy(config.target_macs[config.target_mac_count], clean, MAC_STR_LEN);
      config.target_mac_count++;
    }
    token = strtok(nullptr, ",");
  }
}

// Loaded once at boot into cached globals. The BLE callback never touches
// flash/NVS directly - that was happening on every single advertisement
// before, which is both slow and a source of instability over time.
void loadConfig() {
  preferences.begin("config", true);
  strncpy(g_ssid, preferences.getString("ssid", "").c_str(), sizeof(g_ssid) - 1);
  strncpy(g_pass, preferences.getString("pass", "").c_str(), sizeof(g_pass) - 1);

  strncpy(config.mqtt_server, preferences.getString("mqtt_server", "").c_str(), sizeof(config.mqtt_server) - 1);
  config.mqtt_port = preferences.getString("mqtt_port", "1883").toInt();
  strncpy(config.mqtt_user, preferences.getString("mqtt_user", "").c_str(), sizeof(config.mqtt_user) - 1);
  strncpy(config.mqtt_pass, preferences.getString("mqtt_pass", "").c_str(), sizeof(config.mqtt_pass) - 1);
  strncpy(config.mqtt_topic, preferences.getString("mqtt_topic", "esp32/sensors/").c_str(), sizeof(config.mqtt_topic) - 1);
  config.mqtt_qos = preferences.getString("mqtt_qos", "0").toInt();
  config.mqtt_retain = preferences.getString("mqtt_retain", "false") == "true";

  String macStr = preferences.getString("ble_mac", "");
  parseTargetMacs(macStr.c_str());
  preferences.end();
}

// ============================================================
// BLE SCANNING (runs in its own task, pinned to core 0)
// ============================================================
class MyAdvertisedDeviceCallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice advertisedDevice) override {
    if (!advertisedDevice.haveServiceData()) return;

    SensorPacket pkt;
    esp_bd_addr_t* nativeAddr = advertisedDevice.getAddress().getNative();
    macBytesToStr((uint8_t*)nativeAddr, pkt.mac);

    if (!macMatchesFilter(pkt.mac)) return; // cheap strcmp loop, no flash access

    pkt.rssi = (int8_t)advertisedDevice.getRSSI();
    bytesToHexStr(advertisedDevice.getPayload(), advertisedDevice.getPayloadLength(),
                  pkt.rawData, sizeof(pkt.rawData));
    getIso8601Time(pkt.timestamp, sizeof(pkt.timestamp));

    // Non-blocking send: if the network side is stalled and the queue is
    // full, we drop the packet instead of stalling the BLE task.
    if (xQueueSend(sensorQueue, &pkt, 0) != pdTRUE) {
      g_droppedPackets++;
    }
  }
};

void bleTask(void* param) {
  BLEDevice::init("");
  pBLEScan = BLEDevice::getScan();
  pBLEScan->setAdvertisedDeviceCallbacks(new MyAdvertisedDeviceCallbacks(), true);
  pBLEScan->setActiveScan(true);
  pBLEScan->setInterval(100);
  pBLEScan->setWindow(99);

  for (;;) {
    pBLEScan->start(BLE_SCAN_SECONDS, false);
    pBLEScan->clearResults(); // keeps the BLE library's internal result cache from growing
    vTaskDelay(pdMS_TO_TICKS(BLE_SCAN_REST_MS));
  }
}

// ============================================================
// NETWORKING (runs in loop(), core 1)
// ============================================================
void ensureWifiConnected() {
  if (WiFi.status() == WL_CONNECTED) return;
  unsigned long now = millis();
  if (now - g_lastWifiAttempt < WIFI_RECONNECT_MS) return;
  g_lastWifiAttempt = now;
  Serial.println("[WiFi] Reconnecting...");
  WiFi.disconnect();
  WiFi.begin(g_ssid, g_pass);
}

void ensureMqttConnected() {
  if (mqttClient.connected()) return;
  if (strlen(config.mqtt_server) == 0) return;
  unsigned long now = millis();
  if (now - g_lastMqttAttempt < MQTT_RECONNECT_MS) return;
  g_lastMqttAttempt = now;

  char clientId[32];
  snprintf(clientId, sizeof(clientId), "ESP32-Gateway-%04X", (unsigned int)random(0xffff));

  bool ok = (strlen(config.mqtt_user) > 0)
    ? mqttClient.connect(clientId, config.mqtt_user, config.mqtt_pass)
    : mqttClient.connect(clientId);

  Serial.printf("[MQTT] Connect %s\n", ok ? "OK" : "FAILED");
}

void drainQueueToMqtt() {
  SensorPacket pkt;
  while (mqttClient.connected() && xQueueReceive(sensorQueue, &pkt, 0) == pdTRUE) {
    char payload[200];
    snprintf(payload, sizeof(payload),
      "{\"timestamp\":\"%s\",\"mac\":\"%s\",\"rssi\":%d,\"rawData\":\"%s\"}",
      pkt.timestamp, pkt.mac, pkt.rssi, pkt.rawData);

    if (mqttClient.publish(config.mqtt_topic, payload, config.mqtt_retain)) {
      g_publishedPackets++;
      g_lastPublishMs = millis();
    }
  }
}

void checkHeapHealth() {
  unsigned long now = millis();
  if (now - g_lastHeapCheck < HEAP_CHECK_MS) return;
  g_lastHeapCheck = now;

  uint32_t freeHeap = esp_get_free_heap_size();
  Serial.printf("[Health] free=%u min=%u queue=%d published=%u dropped=%u\n",
                freeHeap, esp_get_minimum_free_heap_size(),
                uxQueueMessagesWaiting(sensorQueue), g_publishedPackets, g_droppedPackets);

  if (freeHeap < HEAP_CRITICAL_BYTES) {
    Serial.println("[Health] CRITICAL heap level - rebooting as a safety measure.");
    delay(200);
    esp_restart();
  }

#if PREVENTIVE_REBOOT_HOURS > 0
  if (now - g_bootMs > (unsigned long)PREVENTIVE_REBOOT_HOURS * 3600000UL) {
    Serial.println("[Health] Scheduled preventive reboot.");
    delay(200);
    esp_restart();
  }
#endif
}

// ============================================================
// WEB UI
// ============================================================
String htmlHeader(const char* title, const char* extraHead = "") {
  String h = "<!DOCTYPE html><html lang=\"en\"><head><meta charset=\"UTF-8\">";
  h += "<meta name=\"viewport\" content=\"width=device-width, initial-scale=1, maximum-scale=1\">";
  h += "<title>"; h += title; h += "</title>";
  h += extraHead;
  h += "<style>";
  h += R"css(
    :root{
      --bg:#0f172a; --card:#1e293b; --text:#e2e8f0; --muted:#94a3b8;
      --accent:#38bdf8; --accent-dark:#0284c7; --ok:#4ade80; --bad:#f87171;
      --border:#334155;
    }
    *{box-sizing:border-box;}
    body{
      margin:0; padding:24px 16px; background:var(--bg); color:var(--text);
      font-family:-apple-system,BlinkMacSystemFont,'Segoe UI',Roboto,Helvetica,Arial,sans-serif;
      display:flex; justify-content:center;
    }
    .container{width:100%; max-width:480px;}
    h2{font-size:1.4rem; margin:0 0 4px;}
    p.subtitle{color:var(--muted); margin:0 0 20px; font-size:0.9rem;}
    .card{
      background:var(--card); border:1px solid var(--border); border-radius:14px;
      padding:20px; margin-bottom:16px; box-shadow:0 4px 16px rgba(0,0,0,0.25);
    }
    .card h3{margin:0 0 14px; font-size:1rem; color:var(--accent);}
    label{display:block; font-size:0.85rem; color:var(--muted); margin:14px 0 6px;}
    label:first-of-type{margin-top:0;}
    input[type=text], input[type=password], input[type=number], select{
      width:100%; padding:12px 14px; border-radius:10px; border:1px solid var(--border);
      background:#0f172a; color:var(--text); font-size:1rem; outline:none;
      transition:border-color .15s;
    }
    input:focus, select:focus{border-color:var(--accent);}
    .row{display:flex; gap:12px;}
    .row > div{flex:1;}
    button, input[type=submit]{
      width:100%; padding:13px; margin-top:18px; border:none; border-radius:10px;
      background:var(--accent); color:#04111f; font-weight:600; font-size:1rem;
      cursor:pointer; transition:background .15s;
    }
    button:hover, input[type=submit]:hover{background:var(--accent-dark); color:#fff;}
    .btn-danger{background:var(--bad); color:#1a0505;}
    .btn-danger:hover{background:#dc2626; color:#fff;}
    .status-grid{display:grid; grid-template-columns:1fr 1fr; gap:10px;}
    .stat{background:#0f172a; border:1px solid var(--border); border-radius:10px; padding:10px 12px;}
    .stat .label{font-size:0.72rem; color:var(--muted); text-transform:uppercase; letter-spacing:.03em;}
    .stat .value{font-size:1.05rem; font-weight:600; margin-top:2px;}
    .badge{display:inline-block; padding:2px 9px; border-radius:999px; font-size:0.75rem; font-weight:600;}
    .badge.ok{background:rgba(74,222,128,0.15); color:var(--ok);}
    .badge.bad{background:rgba(248,113,113,0.15); color:var(--bad);}
    a{color:var(--accent); text-decoration:none; font-size:0.85rem;}
    .footer-links{display:flex; justify-content:space-between; margin-top:6px;}
  )css";
  h += "</style></head><body><div class=\"container\">";
  return h;
}

String htmlFooter() {
  return "</div></body></html>";
}

String getWifiSetupHTML() {
  String h = htmlHeader("WiFi setup");
  h += "<h2>ESP32 Gateway setup</h2><p class=\"subtitle\">Connect this device to your WiFi network</p>";
  h += "<div class=\"card\"><form action=\"/savewifi\" method=\"POST\">";
  h += "<label>Network name (SSID)</label><input type=\"text\" name=\"ssid\" list=\"ssidlist\" autocomplete=\"off\" required>";

  h += "<datalist id=\"ssidlist\">";
  int n = WiFi.scanNetworks();
  for (int i = 0; i < n && i < 20; i++) {
    h += "<option value=\"" + WiFi.SSID(i) + "\">";
  }
  h += "</datalist>";

  h += "<label>Password</label><input type=\"password\" name=\"pass\" required>";
  h += "<input type=\"submit\" value=\"Connect\">";
  h += "</form></div>";
  h += htmlFooter();
  return h;
}

String getMQTTSetupHTML() {
  String h = htmlHeader("ESP32 BLE Gateway");
  h += "<h2>BLE &rarr; MQTT Gateway</h2><p class=\"subtitle\">Sensor gateway configuration</p>";

  bool wifiOk = WiFi.status() == WL_CONNECTED;
  bool mqttOk = mqttClient.connected();
  unsigned long uptimeS = (millis() - g_bootMs) / 1000;

  h += "<div class=\"card\"><h3>Live status</h3><div class=\"status-grid\">";
  h += "<div class=\"stat\"><div class=\"label\">WiFi</div><div class=\"value\"><span class=\"badge " + String(wifiOk ? "ok" : "bad") + "\">" + String(wifiOk ? "Connected" : "Offline") + "</span></div></div>";
  h += "<div class=\"stat\"><div class=\"label\">MQTT</div><div class=\"value\"><span class=\"badge " + String(mqttOk ? "ok" : "bad") + "\">" + String(mqttOk ? "Connected" : "Offline") + "</span></div></div>";
  h += "<div class=\"stat\"><div class=\"label\">Uptime</div><div class=\"value\">" + String(uptimeS / 3600) + "h " + String((uptimeS % 3600) / 60) + "m</div></div>";
  h += "<div class=\"stat\"><div class=\"label\">Free heap</div><div class=\"value\">" + String(esp_get_free_heap_size() / 1024) + " KB</div></div>";
  h += "<div class=\"stat\"><div class=\"label\">Published</div><div class=\"value\">" + String(g_publishedPackets) + "</div></div>";
  h += "<div class=\"stat\"><div class=\"label\">Dropped</div><div class=\"value\">" + String(g_droppedPackets) + "</div></div>";
  h += "</div><div class=\"footer-links\"><a href=\"/status\">Full diagnostics &rarr;</a><a href=\"/\">Refresh</a></div></div>";

  h += "<div class=\"card\"><h3>MQTT broker</h3><form action=\"/savemqtt\" method=\"POST\">";
  h += "<label>Broker address</label><input type=\"text\" name=\"mqtt_server\" value=\"" + String(config.mqtt_server) + "\" placeholder=\"192.168.1.10\" required>";
  h += "<div class=\"row\"><div><label>Port</label><input type=\"number\" name=\"mqtt_port\" value=\"" + String(config.mqtt_port) + "\" required></div>";
  h += "<div><label>QoS</label><select name=\"mqtt_qos\">";
  h += "<option value=\"0\"" + String(config.mqtt_qos == 0 ? " selected" : "") + ">0 - At most once</option>";
  h += "<option value=\"1\"" + String(config.mqtt_qos == 1 ? " selected" : "") + ">1 - At least once</option>";
  h += "</select></div></div>";
  h += "<label>Username (optional)</label><input type=\"text\" name=\"mqtt_user\" value=\"" + String(config.mqtt_user) + "\">";
  h += "<label>Password (optional)</label><input type=\"password\" name=\"mqtt_pass\" value=\"" + String(config.mqtt_pass) + "\">";
  h += "<label>Topic</label><input type=\"text\" name=\"mqtt_topic\" value=\"" + String(config.mqtt_topic) + "\" required>";
  h += "<label>Retain message</label><select name=\"mqtt_retain\">";
  h += "<option value=\"false\"" + String(!config.mqtt_retain ? " selected" : "") + ">False</option>";
  h += "<option value=\"true\"" + String(config.mqtt_retain ? " selected" : "") + ">True</option>";
  h += "</select>";

  h += "<h3 style=\"margin-top:22px;\">BLE filtering</h3>";
  h += "<label>Target MAC addresses (comma separated, blank = accept all)</label>";
  String macJoined = "";
  for (uint8_t i = 0; i < config.target_mac_count; i++) {
    if (i > 0) macJoined += ", ";
    macJoined += config.target_macs[i];
  }
  h += "<input type=\"text\" name=\"ble_mac\" value=\"" + macJoined + "\" placeholder=\"C300006C5E3F, AABBCCDDEEFF\">";
  h += "<input type=\"submit\" value=\"Save &amp; reboot\">";
  h += "</form></div>";

  h += "<div class=\"card\"><h3>Danger zone</h3><form action=\"/resetwifi\" method=\"POST\" onsubmit=\"return confirm('This will erase all settings. Continue?');\">";
  h += "<button type=\"submit\" class=\"btn-danger\">Factory reset &amp; reboot</button></form></div>";

  h += htmlFooter();
  return h;
}

String getStatusHTML() {
  String h = htmlHeader("Gateway status", "<meta http-equiv=\"refresh\" content=\"5\">");
  h += "<h2>Live diagnostics</h2><p class=\"subtitle\">Auto-refreshes every 5s</p>";

  bool wifiOk = WiFi.status() == WL_CONNECTED;
  bool mqttOk = mqttClient.connected();
  unsigned long uptimeS = (millis() - g_bootMs) / 1000;
  unsigned long sincePublishS = g_lastPublishMs > 0 ? (millis() - g_lastPublishMs) / 1000 : 0;

  h += "<div class=\"card\"><div class=\"status-grid\">";
  h += "<div class=\"stat\"><div class=\"label\">WiFi</div><div class=\"value\"><span class=\"badge " + String(wifiOk ? "ok" : "bad") + "\">" + String(wifiOk ? "Connected" : "Offline") + "</span></div></div>";
  h += "<div class=\"stat\"><div class=\"label\">RSSI</div><div class=\"value\">" + String(wifiOk ? WiFi.RSSI() : 0) + " dBm</div></div>";
  h += "<div class=\"stat\"><div class=\"label\">MQTT</div><div class=\"value\"><span class=\"badge " + String(mqttOk ? "ok" : "bad") + "\">" + String(mqttOk ? "Connected" : "Offline") + "</span></div></div>";
  h += "<div class=\"stat\"><div class=\"label\">Uptime</div><div class=\"value\">" + String(uptimeS / 3600) + "h " + String((uptimeS % 3600) / 60) + "m</div></div>";
  h += "<div class=\"stat\"><div class=\"label\">Free heap</div><div class=\"value\">" + String(esp_get_free_heap_size() / 1024) + " KB</div></div>";
  h += "<div class=\"stat\"><div class=\"label\">Min free heap</div><div class=\"value\">" + String(esp_get_minimum_free_heap_size() / 1024) + " KB</div></div>";
  h += "<div class=\"stat\"><div class=\"label\">Queue depth</div><div class=\"value\">" + String(uxQueueMessagesWaiting(sensorQueue)) + " / " + String(QUEUE_LENGTH) + "</div></div>";
  h += "<div class=\"stat\"><div class=\"label\">Published</div><div class=\"value\">" + String(g_publishedPackets) + "</div></div>";
  h += "<div class=\"stat\"><div class=\"label\">Dropped</div><div class=\"value\">" + String(g_droppedPackets) + "</div></div>";
  h += "<div class=\"stat\"><div class=\"label\">Last publish</div><div class=\"value\">" + (g_lastPublishMs > 0 ? (String(sincePublishS) + "s ago") : String("never")) + "</div></div>";
  h += "</div></div>";
  h += "<a href=\"/\">&larr; Back to configuration</a>";
  h += htmlFooter();
  return h;
}

// ============================================================
// REQUEST HANDLERS
// ============================================================
void handleAPRoot() { server.send(200, "text/html", getWifiSetupHTML()); }
void handleSTARoot() { server.send(200, "text/html", getMQTTSetupHTML()); }
void handleStatus() { server.send(200, "text/html", getStatusHTML()); }

void handleSaveWiFi() {
  if (!server.hasArg("ssid") || !server.hasArg("pass")) {
    server.send(400, "text/plain", "Missing fields");
    return;
  }
  String ssid = server.arg("ssid");
  String pass = server.arg("pass");

  WiFi.begin(ssid.c_str(), pass.c_str());
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 15) { delay(1000); attempts++; }

  if (WiFi.status() == WL_CONNECTED) {
    preferences.begin("config", false);
    preferences.putString("ssid", ssid);
    preferences.putString("pass", pass);
    preferences.end();

    String ip = WiFi.localIP().toString();
    String h = htmlHeader("Connected");
    h += "<div class=\"card\" style=\"text-align:center;\"><h3>Connected!</h3>";
    h += "<p class=\"subtitle\">Open <a href=\"http://" + ip + "\">http://" + ip + "</a> to finish setup.</p>";
    h += "<p class=\"subtitle\">Rebooting&hellip;</p></div>";
    h += htmlFooter();
    server.send(200, "text/html", h);
    delay(2500);
    esp_restart();
  } else {
    String h = htmlHeader("Connection failed");
    h += "<div class=\"card\" style=\"text-align:center;\"><h3>Could not connect</h3>";
    h += "<p class=\"subtitle\">Check the password and try again.</p>";
    h += "<button onclick=\"history.back()\">Go back</button></div>";
    h += htmlFooter();
    server.send(200, "text/html", h);
    WiFi.disconnect();
  }
}

void handleSaveMQTT() {
  if (!server.hasArg("mqtt_server")) {
    server.send(400, "text/plain", "Missing fields");
    return;
  }
  preferences.begin("config", false);
  preferences.putString("mqtt_server", server.arg("mqtt_server"));
  preferences.putString("mqtt_port", server.arg("mqtt_port"));
  preferences.putString("mqtt_user", server.arg("mqtt_user"));
  preferences.putString("mqtt_pass", server.arg("mqtt_pass"));
  preferences.putString("mqtt_topic", server.arg("mqtt_topic"));
  preferences.putString("mqtt_qos", server.arg("mqtt_qos"));
  preferences.putString("mqtt_retain", server.arg("mqtt_retain"));
  preferences.putString("ble_mac", server.arg("ble_mac"));
  preferences.end();

  String h = htmlHeader("Saved");
  h += "<div class=\"card\" style=\"text-align:center;\"><h3>Configuration saved</h3><p class=\"subtitle\">Rebooting now&hellip;</p></div>";
  h += htmlFooter();
  server.send(200, "text/html", h);
  delay(1500);
  esp_restart();
}

void handleResetWiFi() {
  preferences.begin("config", false);
  preferences.clear();
  preferences.end();

  String h = htmlHeader("Reset");
  h += "<div class=\"card\" style=\"text-align:center;\"><h3>Settings cleared</h3><p class=\"subtitle\">Rebooting&hellip;</p></div>";
  h += htmlFooter();
  server.send(200, "text/html", h);
  delay(1500);
  esp_restart();
}

// ============================================================
// SETUP / LOOP
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(200);
  g_bootMs = millis();

  loadConfig();
  sensorQueue = xQueueCreate(QUEUE_LENGTH, sizeof(SensorPacket));

  if (strlen(g_ssid) == 0) {
    g_configMode = true;
    WiFi.mode(WIFI_AP_STA); // AP_STA so we can still scan for SSIDs to show in setup form
    WiFi.softAP("ESP32-Gateway-AP");
    server.on("/", HTTP_GET, handleAPRoot);
    server.on("/savewifi", HTTP_POST, handleSaveWiFi);
    server.begin();
    Serial.println("[Setup] AP mode - connect to ESP32-Gateway-AP to configure WiFi");
    return;
  }

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(g_ssid, g_pass);

  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 20) { delay(500); attempts++; }

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[Setup] Could not connect with saved credentials, clearing and falling back to AP mode");
    preferences.begin("config", false);
    preferences.clear();
    preferences.end();
    delay(500);
    esp_restart();
  }

  configTime(0, 0, "pool.ntp.org", "time.nist.gov");

  server.on("/", HTTP_GET, handleSTARoot);
  server.on("/savemqtt", HTTP_POST, handleSaveMQTT);
  server.on("/resetwifi", HTTP_POST, handleResetWiFi);
  server.on("/status", HTTP_GET, handleStatus);
  server.begin();

  if (strlen(config.mqtt_server) > 0) {
    mqttClient.setServer(config.mqtt_server, config.mqtt_port);
    mqttClient.setBufferSize(512);
  }

  // BLE scanning lives entirely on core 0, fully decoupled from the
  // WiFi/MQTT/web server work happening in loop() on core 1.
  xTaskCreatePinnedToCore(bleTask, "BLE_Scan_Task", 4096, nullptr, 1, nullptr, 0);

  Serial.println("[Setup] Gateway ready");
}

void loop() {
  if (g_configMode) {
    server.handleClient();
    return;
  }

  server.handleClient();
  ensureWifiConnected();

  if (WiFi.status() == WL_CONNECTED) {
    ensureMqttConnected();
    mqttClient.loop();
    drainQueueToMqtt();
  }

  checkHeapHealth();
}