#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <HTTPClient.h>



// Falls das Display leer bleibt, 0x27 durch 0x3F ersetzen
LiquidCrystal_I2C lcd(0x27, 16, 2);
unsigned long lastDisplayUpdate = 0;

WebServer server(80);
Preferences prefs;

void onWiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
  if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
    Serial.printf("\n[WiFi-Disconnect] Grund-Code: %d\n", info.wifi_sta_disconnected.reason);
  }
}

const char* ap_ssid = "ESP32-Raum-Radar";
const char* ap_pass = "12345678";

bool isConnected = false;
bool standaloneMode = false;
const int RADAR_BOOT_PIN = 0; // Eingebaute BOOT-Taste auf jedem ESP32
unsigned long bootPressStart = 0;
bool bootHandled = false;

String webhookUrl = "";
unsigned long lastWebhookTrigger = 0;

typedef struct __attribute__((packed)) struct_message {
  int id;
  int rssi;
  float motion;
  float drop;
} struct_message;

// NEU: Kompaktes ESP-NOW-Paket, mit dem Satelliten fremde Router-RSSIs melden (id = 77)
typedef struct __attribute__((packed)) struct_scan_report {
  uint8_t msgType;      // 77 = Nachbar-Router-Report vom Satelliten
  uint8_t satId;        // ID des meldenden Satelliten (2..9)
  uint8_t targetBssid[6]; // MAC/BSSID des gescannten Nachbar-Routers
  int8_t rssi;          // Gemessener RSSI beim Satelliten
} struct_scan_report;

struct SatNode {
  bool active;
  bool isEspNode;       // true = echter ESP32-Satellit, false = umliegender WLAN-Router
  uint8_t mac[6];       // MAC des ESP32 oder BSSID des Routers
  char name[33];        // "ESP32-Sat" oder SSID des Routers
  int channel;          // WLAN-Kanal des Routers
  int rssi;
  float motion;
  float drop;
  int directRssi;       // Direktverbindung ESP32-Sat <-> Haupt-ESP32
  float directMotion;
  float baselineRssi;
  unsigned long lastSeen;
  int peerRssi[8];      // NEU: RSSI dieses Routers aus Sicht der Satelliten (Index 0..7 -> Sat 2..9)
  unsigned long peerSeen[8]; // NEU: Zeitstempel der letzten Satelliten-Messung
};

const int MAX_SATS = 8; // Bis zu 8 Satelliten/Router gleichzeitig (Slots 2 bis 9)
SatNode sats[MAX_SATS];
int satSamples[MAX_SATS][15];
int satIdx[MAX_SATS] = {0};
bool satFull[MAX_SATS] = {false};

int satDirectSamples[MAX_SATS][12];
int satDirectIdx[MAX_SATS] = {0};
bool satDirectFull[MAX_SATS] = {false};

volatile int latestRouterSatRssi[MAX_SATS] = {-65, -65, -65, -65, -65, -65, -65, -65};
volatile unsigned long latestRouterSatSeen[MAX_SATS] = {0};

bool pairingMode = false;
unsigned long pairingEndTime = 0;
volatile bool pendingSave = false;
unsigned long lastMultiChanScan = 0;

void sendCorsHeaders();
void startStandaloneMode();

void saveSatellites() {
  prefs.begin("hybrid-sats2", false);
  prefs.putBytes("sats", sats, sizeof(sats));
  prefs.end();
}

void loadSatellites() {
  memset(sats, 0, sizeof(sats));
  prefs.begin("hybrid-sats2", true);
  if (prefs.getBytesLength("sats") == sizeof(sats)) {
    prefs.getBytes("sats", sats, sizeof(sats));
  }
  prefs.end();
  for (int i = 0; i < MAX_SATS; i++) {
    sats[i].lastSeen = 0;
    sats[i].rssi = -65;
    sats[i].baselineRssi = -65.0;
    sats[i].motion = 0.0;
    sats[i].drop = 0.0;
    sats[i].directRssi = -60;
    sats[i].directMotion = 0.0;
    latestRouterSatSeen[i] = 0;
    for (int p = 0; p < MAX_SATS; p++) {
      sats[i].peerRssi[p] = 0;
      sats[i].peerSeen[p] = 0;
    }
  }
}
 
  

void autoDiscoverRouters() {
  uint8_t* mainBssid = WiFi.BSSID();
  int n = WiFi.scanNetworks(false, true, false, 180);

  for (int i = 0; i < MAX_SATS; i++) {
    if (!sats[i].isEspNode) {
      memset(&sats[i], 0, sizeof(SatNode));
      satIdx[i] = 0;
      satFull[i] = false;
      latestRouterSatSeen[i] = 0;
    }
  }

  int indices[n];
  for (int i = 0; i < n; i++) indices[i] = i;
  for (int i = 0; i < n - 1; i++) {
    for (int j = i + 1; j < n; j++) {
      if (WiFi.RSSI(indices[j]) > WiFi.RSSI(indices[i])) {
        int tmp = indices[i]; indices[i] = indices[j]; indices[j] = tmp;
      }
    }
  }

  for (int k = 0; k < n; k++) {
    int i = indices[k];
    uint8_t* bssid = WiFi.BSSID(i);
    if (mainBssid && memcmp(bssid, mainBssid, 6) == 0) continue;

    int slot = -1;
    for (int s = 0; s < MAX_SATS; s++) {
      if (!sats[s].active) { slot = s; break; }
    }
    if (slot == -1) break;

    sats[slot].active = true;
    sats[slot].isEspNode = false;
    sats[slot].channel = WiFi.channel(i);
    memcpy(sats[slot].mac, bssid, 6);

    String sName = WiFi.SSID(i);
    if (sName.length() == 0) {
      char macStr[20];
      snprintf(macStr, sizeof(macStr), "AP-%02X:%02X:%02X", bssid[3], bssid[4], bssid[5]);
      sName = String(macStr);
    }
    sName.toCharArray(sats[slot].name, 32);

    int r = WiFi.RSSI(i);
    sats[slot].rssi = r;
    sats[slot].baselineRssi = r;
    latestRouterSatRssi[slot] = r;
    latestRouterSatSeen[slot] = millis();
  }
  WiFi.scanDelete();
  saveSatellites();
}

void updateMultiChannelRouters() {
  bool hasForeignChannel = false;
  int myChan = WiFi.channel();
  for (int i = 0; i < MAX_SATS; i++) {
    if (sats[i].active && !sats[i].isEspNode && sats[i].channel != myChan) {
      hasForeignChannel = true;
      break;
    }
  }
  if (!hasForeignChannel) return;
  if (millis() - lastMultiChanScan < 8000) return;
  lastMultiChanScan = millis();

  int scanStatus = WiFi.scanComplete();
  if (scanStatus == WIFI_SCAN_FAILED) {
    WiFi.scanNetworks(true, true, false, 80);
    return;
  }
  if (scanStatus >= 0) {
    for (int k = 0; k < scanStatus; k++) {
      uint8_t* bssid = WiFi.BSSID(k);
      for (int i = 0; i < MAX_SATS; i++) {
        if (sats[i].active && !sats[i].isEspNode && memcmp(bssid, sats[i].mac, 6) == 0) {
          latestRouterSatRssi[i] = WiFi.RSSI(k);
          latestRouterSatSeen[i] = millis();
          break;
        }
      }
    }
    WiFi.scanDelete();
    WiFi.scanNetworks(true, true, false, 80);
  }
}
void onDataRecv(const esp_now_recv_info_t * info, const uint8_t *incomingData, int len) {
  // NEU: Nachbar-Router-Messwerte von ESP32-Satelliten entgegennehmen
  if (len == sizeof(struct_scan_report) && incomingData[0] == 77) {
    struct_scan_report rep;
    memcpy(&rep, incomingData, sizeof(rep));
    int satIdx = rep.satId - 2;
    if (satIdx >= 0 && satIdx < MAX_SATS && sats[satIdx].active && sats[satIdx].isEspNode) {
      for (int i = 0; i < MAX_SATS; i++) {
        if (sats[i].active && !sats[i].isEspNode && memcmp(sats[i].mac, rep.targetBssid, 6) == 0) {
          sats[i].peerRssi[satIdx] = rep.rssi;
          sats[i].peerSeen[satIdx] = millis();
          break;
        }
      }
    }
    return;
  }

  if (len != sizeof(struct_message)) return;
  struct_message msg;
  memcpy(&msg, incomingData, sizeof(msg));

  if (msg.id == 99 && pairingMode && millis() < pairingEndTime) {
    int slot = -1;
    for (int i = 0; i < MAX_SATS; i++) {
      if (sats[i].active && sats[i].isEspNode && memcmp(sats[i].mac, info->src_addr, 6) == 0) {
        slot = i; break;
      }
    }
    if (slot == -1) {
      for (int i = 0; i < MAX_SATS; i++) {
        if (!sats[i].active) { slot = i; break; }
      }
    }
    if (slot == -1) {
      for (int i = 0; i < MAX_SATS; i++) {
        if (!sats[i].isEspNode) { slot = i; break; }
      }
    }

    if (slot != -1) {
      memset(&sats[slot], 0, sizeof(SatNode));
      sats[slot].active = true;
      sats[slot].isEspNode = true;
      sats[slot].channel = WiFi.channel();
      memcpy(sats[slot].mac, info->src_addr, 6);
      snprintf(sats[slot].name, 32, "ESP32-E%d", slot + 2);
      sats[slot].lastSeen = millis();
      pendingSave = true;

      esp_now_peer_info_t peerInfo;
      memset(&peerInfo, 0, sizeof(peerInfo));
      memcpy(peerInfo.peer_addr, info->src_addr, 6);
      peerInfo.channel = 0;
      peerInfo.ifidx = WIFI_IF_STA;
      peerInfo.encrypt = false;
      esp_now_del_peer(info->src_addr);
      esp_now_add_peer(&peerInfo);

      struct_message reply;
      reply.id = slot + 2;
      reply.rssi = WiFi.channel();
      reply.motion = 0;
      reply.drop = 0;
      esp_now_send(info->src_addr, (uint8_t *)&reply, sizeof(reply));
      delay(15);
      esp_now_send(info->src_addr, (uint8_t *)&reply, sizeof(reply));
      pairingMode = false;
    }
    return;
  }

  int idx = msg.id - 2;
  if (idx >= 0 && idx < MAX_SATS && sats[idx].active && sats[idx].isEspNode) {
    if (memcmp(sats[idx].mac, info->src_addr, 6) == 0) {
      sats[idx].rssi = msg.rssi;
      sats[idx].motion = msg.motion;
      sats[idx].drop = msg.drop;
      sats[idx].lastSeen = millis();

      if (info->rx_ctrl) {
        int dRssi = info->rx_ctrl->rssi;
        sats[idx].directRssi = dRssi;
        satDirectSamples[idx][satDirectIdx[idx]] = dRssi;
        satDirectIdx[idx]++;
        if (satDirectIdx[idx] >= 12) {
          satDirectIdx[idx] = 0;
          satDirectFull[idx] = true;
        }
        if (satDirectFull[idx]) {
          float sum = 0;
          for (int k = 0; k < 12; k++) sum += satDirectSamples[idx][k];
          float mean = sum / 12.0;
          float sq = 0;
          for (int k = 0; k < 12; k++) sq += pow(satDirectSamples[idx][k] - mean, 2);
          sats[idx].directMotion = sq / 12.0;
        }
      }
    }
  }
}

void handlePairStart() {
  sendCorsHeaders();
  pairingMode = true;
  pairingEndTime = millis() + 30000;
  server.send(200, "application/json", "{\"status\":\"pairing\",\"sec\":30}");
}

void handleScanSats() {
  sendCorsHeaders();
  autoDiscoverRouters();
  server.send(200, "application/json", "{\"status\":\"scanned\"}");
}

void handleClearSats() {
  sendCorsHeaders();
  memset(sats, 0, sizeof(sats));
  saveSatellites();
  server.send(200, "application/json", "{\"status\":\"cleared\"}");
}

const int SAMPLE_SIZE = 20;
const int CSI_SUBS = 24; // 24 aktive Subcarrier einzeln auswerten
int rssiSamples[SAMPLE_SIZE];
float csiSubHistory[CSI_SUBS][SAMPLE_SIZE];
int sampleIndex = 0;
bool bufferFull = false;

float currentVariance = 0.0;
float baselineRssi = -55.0;
float rssiDrop = 0.0;
int currentRssi = 0;
unsigned long lastSampleTime = 0;
volatile int latestE1SniffRssi = -55;
volatile float latestCsiSubs[CSI_SUBS] = {0};
volatile bool hasCsiData = false;
uint8_t routerBssid[6];
bool hasRouterBssid = false;

void wifiCsiCallback(void *ctx, wifi_csi_info_t *data) {
  if (!data || !data->buf || data->len < 56) return;
  if (hasRouterBssid && memcmp(data->mac, routerBssid, 6) != 0) return;

  int8_t *buf = data->buf;
  int pairs = data->len / 2;

  for (int i = 0; i < CSI_SUBS; i++) {
    int subIdx = i + 4;
    if (subIdx < pairs) {
      float imag = (float)buf[subIdx * 2];
      float real = (float)buf[subIdx * 2 + 1];
      // Exponentielle Glättung pro Subcarrier gegen Paket-Rauschen
      float amp = sqrtf(real * real + imag * imag);
      latestCsiSubs[i] = (latestCsiSubs[i] * 0.65f) + (amp * 0.35f);
    }
  }
  hasCsiData = true;
}

void e1PromiscuousCb(void* buf, wifi_promiscuous_pkt_type_t type) {
  if (type != WIFI_PKT_MGMT) return;
  const wifi_promiscuous_pkt_t* pkt = (wifi_promiscuous_pkt_t*)buf;
  const uint8_t* payload = pkt->payload;
  if (payload[0] != 0x80) return;

  if (hasRouterBssid && memcmp(payload + 16, routerBssid, 6) == 0) {
    latestE1SniffRssi = pkt->rx_ctrl.rssi;
    return;
  }

  for (int i = 0; i < MAX_SATS; i++) {
    if (sats[i].active && !sats[i].isEspNode && memcmp(payload + 16, sats[i].mac, 6) == 0) {
      latestRouterSatRssi[i] = pkt->rx_ctrl.rssi;
      latestRouterSatSeen[i] = millis();
      break;
    }
  }
}

void updateMotionSensor() {
  if (!isConnected) return;
  if (millis() - lastSampleTime < 45) return;
  lastSampleTime = millis();

  currentRssi = hasRouterBssid ? latestE1SniffRssi : WiFi.RSSI();
  rssiSamples[sampleIndex] = currentRssi;
  for (int s = 0; s < CSI_SUBS; s++) {
    csiSubHistory[s][sampleIndex] = hasCsiData ? latestCsiSubs[s] : 0.0f;
  }
  sampleIndex++;

  if (sampleIndex >= SAMPLE_SIZE) {
    sampleIndex = 0;
    bufferFull = true;
  }

  if (!bufferFull) {
    baselineRssi = currentRssi;
  } else {
    float sum = 0;
    for (int i = 0; i < SAMPLE_SIZE; i++) sum += rssiSamples[i];
    float mean = sum / SAMPLE_SIZE;

    float sqDiffSum = 0;
    for (int i = 0; i < SAMPLE_SIZE; i++) sqDiffSum += pow(rssiSamples[i] - mean, 2);
    float rssiVar = sqDiffSum / SAMPLE_SIZE;

    // Varianz für jeden der 24 Subcarrier einzeln berechnen und mitteln
    float csiVarTotal = 0.0f;
    if (hasCsiData) {
      for (int s = 0; s < CSI_SUBS; s++) {
        float subSum = 0.0f;
        for (int i = 0; i < SAMPLE_SIZE; i++) subSum += csiSubHistory[s][i];
        float subMean = subSum / SAMPLE_SIZE;
        float subSq = 0.0f;
        for (int i = 0; i < SAMPLE_SIZE; i++) {
          float d = csiSubHistory[s][i] - subMean;
          subSq += d * d;
        }
        csiVarTotal += (subSq / SAMPLE_SIZE);
      }
      csiVarTotal = (csiVarTotal / CSI_SUBS) * 0.55f;
    }

    currentVariance = max(rssiVar, (rssiVar * 0.4f) + csiVarTotal);

    if (currentVariance < 1.2) {
      baselineRssi = (baselineRssi * 0.95) + (mean * 0.05);
    }
    rssiDrop = abs(baselineRssi - currentRssi);
  }

  for (int i = 0; i < MAX_SATS; i++) {
    if (!sats[i].active || sats[i].isEspNode) continue;
    sats[i].lastSeen = latestRouterSatSeen[i];

    if (sats[i].lastSeen > 0 && (millis() - sats[i].lastSeen < 18000)) {
      int r = latestRouterSatRssi[i];
      sats[i].rssi = r;
      satSamples[i][satIdx[i]] = r;
      satIdx[i]++;
      if (satIdx[i] >= 15) {
        satIdx[i] = 0;
        satFull[i] = true;
      }

      if (!satFull[i]) {
        sats[i].baselineRssi = r;
      } else {
        float sSum = 0;
        for (int k = 0; k < 15; k++) sSum += satSamples[i][k];
        float sMean = sSum / 15.0;
        float sSq = 0;
        for (int k = 0; k < 15; k++) sSq += pow(satSamples[i][k] - sMean, 2);

        sats[i].motion = sSq / 15.0;
        if (sats[i].motion < 1.2) {
          sats[i].baselineRssi = (sats[i].baselineRssi * 0.95) + (sMean * 0.05);
        }
        sats[i].drop = abs(sats[i].baselineRssi - r);
      }
    }
  }
}


void sendCorsHeaders() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
}

void handleOptions() {
  sendCorsHeaders();
  server.send(204);
}

void handleWebhook() {
  sendCorsHeaders();
  if (server.hasArg("url")) {
    webhookUrl = server.arg("url");
    prefs.begin("wifi-cfg", false);
    prefs.putString("webhook", webhookUrl);
    prefs.end();
    server.send(200, "application/json", "{\"status\":\"saved\"}");
    return;
  }
  if (webhookUrl.length() > 8 && millis() - lastWebhookTrigger > 10000) {
    lastWebhookTrigger = millis();
    String zone = server.hasArg("zone") ? server.arg("zone") : "Raum";
    HTTPClient http;
    http.setTimeout(1500);
    http.begin(webhookUrl);
    http.addHeader("Content-Type", "application/json");
    http.POST("{\"event\":\"motion\",\"zone\":\"" + zone + "\"}");
    http.end();
    server.send(200, "application/json", "{\"status\":\"triggered\"}");
    return;
  }
  server.send(200, "application/json", "{\"webhook\":\"" + webhookUrl + "\"}");
}

void handleCalibrate() {
  sendCorsHeaders();
  if (currentRssi != 0) {
    baselineRssi = currentRssi;
        for (int i = 0; i < SAMPLE_SIZE; i++) {
      rssiSamples[i] = currentRssi;
      for (int s = 0; s < CSI_SUBS; s++) csiSubHistory[s][i] = latestCsiSubs[s];
    }
    currentVariance = 0.0;
    rssiDrop = 0.0;
  }

  WiFi.scanDelete();

  int homeChan = WiFi.channel();
  struct_message calCmd;
  calCmd.id = 88;
  calCmd.rssi = homeChan;
  calCmd.motion = 0;
  calCmd.drop = 0;

  uint8_t bcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  esp_now_peer_info_t bcastPeer = {};
  memcpy(bcastPeer.peer_addr, bcast, 6);
  bcastPeer.channel = 0;
  bcastPeer.ifidx = WIFI_IF_STA;
  bcastPeer.encrypt = false;
  esp_now_del_peer(bcast);
  esp_now_add_peer(&bcastPeer);
  esp_now_send(bcast, (uint8_t *)&calCmd, sizeof(calCmd));

  for (int i = 0; i < MAX_SATS; i++) {
    if (!sats[i].active) continue;
    sats[i].motion = 0.0;
    sats[i].drop = 0.0;
    if (sats[i].isEspNode) {
      sats[i].directMotion = 0.0;

      esp_now_peer_info_t peerInfo = {};
      memcpy(peerInfo.peer_addr, sats[i].mac, 6);
      peerInfo.channel = 0;
      peerInfo.ifidx = WIFI_IF_STA;
      peerInfo.encrypt = false;
      esp_now_del_peer(sats[i].mac);
      esp_now_add_peer(&peerInfo);

      esp_now_send(sats[i].mac, (uint8_t *)&calCmd, sizeof(calCmd));
      delay(10);
      esp_now_send(sats[i].mac, (uint8_t *)&calCmd, sizeof(calCmd));
    } else if (sats[i].rssi != 0) {
      sats[i].baselineRssi = sats[i].rssi;
      for (int k = 0; k < 15; k++) satSamples[i][k] = sats[i].rssi;
    }
  }

  server.send(200, "application/json", "{\"status\":\"calibrated\",\"baseline\":" + String(baselineRssi, 1) + "}");
}

void handleData() {
  sendCorsHeaders();
  static char jsonBuf[3584];
  char cleanSsid[33];
    if (standaloneMode) {
    strncpy(cleanSsid, "Autark-Modus", 32);
  } else {
    WiFi.SSID().toCharArray(cleanSsid, 32);
  }
  for (int i = 0; cleanSsid[i]; i++) {
    if (cleanSsid[i] == '"' || cleanSsid[i] == '\\') cleanSsid[i] = ' ';
  }

  int len = snprintf(jsonBuf, sizeof(jsonBuf),
    "{\"rssi\":%d,\"main_ssid\":\"%s\",\"csi\":%s,\"motion\":%.2f,\"drop\":%.2f,\"pairing\":%s,\"sats\":[",
    currentRssi,
    cleanSsid,
    hasCsiData ? "true" : "false",
    currentVariance,
    rssiDrop,
    (pairingMode && millis() < pairingEndTime) ? "true" : "false"
  );

    for (int i = 0; i < MAX_SATS; i++) {
    bool on = sats[i].active && (sats[i].lastSeen > 0) && (millis() - sats[i].lastSeen < 18000);
    char safeName[33];
    strncpy(safeName, sats[i].name, 32);
    safeName[32] = '\0';
    for (int c = 0; safeName[c]; c++) {
      if (safeName[c] == '"' || safeName[c] == '\\') safeName[c] = ' ';
    }

    char peerStr[96] = "[";
    int pLen = 1;
    for (int p = 0; p < MAX_SATS; p++) {
      int val = (sats[i].peerSeen[p] > 0 && (millis() - sats[i].peerSeen[p] < 30000)) ? sats[i].peerRssi[p] : 0;
      pLen += snprintf(peerStr + pLen, sizeof(peerStr) - pLen, "%s%d", (p > 0) ? "," : "", val);
    }
    snprintf(peerStr + pLen, sizeof(peerStr) - pLen, "]");

    len += snprintf(jsonBuf + len, sizeof(jsonBuf) - len,
      "%s{\"id\":%d,\"is_esp\":%s,\"name\":\"%s\",\"paired\":%s,\"online\":%s,\"rssi\":%d,\"motion\":%.2f,\"drop\":%.2f,\"d_rssi\":%d,\"d_mot\":%.2f,\"peer_rssi\":%s}",
      (i > 0) ? "," : "",
      i + 2,
      sats[i].isEspNode ? "true" : "false",
      safeName,
      sats[i].active ? "true" : "false",
      on ? "true" : "false",
      sats[i].rssi,
      sats[i].motion,
      sats[i].drop,
      sats[i].directRssi,
      sats[i].directMotion,
      peerStr
    );
  }

  snprintf(jsonBuf + len, sizeof(jsonBuf) - len, "]}");
  server.send(200, "application/json", jsonBuf);
}

void handleScan() {
  sendCorsHeaders();
  int n = WiFi.scanNetworks();
  String json = "[";
  for (int i = 0; i < n; i++) {
    if (i > 0) json += ",";
    String s = WiFi.SSID(i);
    s.replace("\"", "\\\"");
    json += "{\"ssid\":\"" + s + "\",\"rssi\":" + String(WiFi.RSSI(i)) + "}";
  }
  json += "]";
  WiFi.scanDelete();
  server.send(200, "application/json", json);
}

void handleSaveWifi() {
  sendCorsHeaders();
  String newSsid = server.arg("ssid");
  String newPass = server.arg("pass");
  newSsid.trim();

  if (newSsid.length() > 0) {
    prefs.begin("wifi-cfg", false);
    prefs.putString("ssid", newSsid);
    prefs.putString("pass", newPass);
    prefs.end();

    String html = "<!DOCTYPE html><html lang='de'><head><meta charset='UTF-8'><meta name='viewport' content='width=device-width, initial-scale=1.0'>";
    html += "<style>body{font-family:sans-serif;background:#121212;color:#fff;text-align:center;padding:40px;}</style></head><body>";
    html += "<h2 style='color:#00e676;'>WLAN gespeichert!</h2>";
    html += "<p>Haupt-ESP32 startet neu und verbindet sich mit <strong>" + newSsid + "</strong>.</p>";
    html += "</body></html>";
    server.send(200, "text/html", html);
    
    // Wichtig: Dem Webserver Zeit geben, die Seite fertig auszuliefern
    unsigned long t = millis();
    while (millis() - t < 1500) {
      server.handleClient();
      delay(10);
    }
    WiFi.softAPdisconnect(true);
    delay(300);
    ESP.restart();
  } else {
    server.send(400, "text/plain", "SSID fehlt");
  }
}

void handleResetWifi() {
  sendCorsHeaders();
  prefs.begin("wifi-cfg", false);
  prefs.clear();
  prefs.end();
  server.send(200, "text/plain", "WLAN geloescht. Neustart in Setup-Modus...");
  delay(1000);
  ESP.restart();
}

const char setup_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="de">
<head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>ESP32 WLAN-Setup</title>
<style>
  body { font-family: sans-serif; background: #121212; color: #fff; text-align: center; padding: 20px; }
  .box { max-width: 400px; margin: 0 auto; background: #1e1e1e; padding: 20px; border-radius: 10px; border: 1px solid #333; }
  input, button { width: 100%; padding: 10px; margin: 8px 0; border-radius: 6px; border: 1px solid #444; background: #2a2a2a; color: #fff; box-sizing: border-box; }
  button { background: #00c853; color: #000; font-weight: bold; cursor: pointer; }
  button.scan-btn { background: #2979ff; color: #fff; margin-bottom: 12px; }
  button.auto-btn { background: #ff9100; color: #000; margin-top: 14px; }
  #netList { text-align: left; max-height: 180px; overflow-y: auto; margin-bottom: 10px; border: 1px solid #333; border-radius: 6px; background: #161616; }
  .net-item { padding: 9px 12px; border-bottom: 1px solid #2a2a2a; cursor: pointer; display: flex; justify-content: space-between; font-size: 0.9em; }
  .net-item:hover { background: #2a2a2a; color: #00e5ff; }
  .net-item:last-child { border-bottom: none; }
</style>
</head>
<body>
  <div class="box">
    <h2>ESP32 Raum-Radar Setup</h2>
    <button type="button" class="scan-btn" onclick="scanWifi()">WLAN-Netzwerke suchen</button>
    <div id="netList"><div style="padding:10px;color:#888;text-align:center;">Suche laeuft...</div></div>
    <form action="/savewifi" method="POST">
      <input type="text" id="ssidInput" name="ssid" placeholder="WLAN Name (SSID)" required>
      <input type="password" name="pass" placeholder="WLAN Passwort">
      <button type="submit">Speichern & Verbinden</button>
    </form>
    <hr style="border:0; border-top:1px solid #333; margin: 16px 0;">
    <button type="button" class="auto-btn" onclick="enableStandalone()">Ohne WLAN starten (Autark-Modus)</button>
  </div>
<script>
  function scanWifi() {
    const list = document.getElementById('netList');
    list.innerHTML = '<div style="padding:10px;color:#00e5ff;text-align:center;">Scanne Umgebung...</div>';
    fetch('/scan')
      .then(r => r.json())
      .then(nets => {
        if (!nets || nets.length === 0) {
          list.innerHTML = '<div style="padding:10px;color:#ff5252;text-align:center;">Keine Netzwerke gefunden.</div>';
          return;
        }
        nets.sort((a, b) => b.rssi - a.rssi);
        list.innerHTML = '';
        nets.forEach(n => {
          if (!n.ssid) return;
          const div = document.createElement('div');
          div.className = 'net-item';
          div.innerHTML = '<span>' + n.ssid + '</span><span style="color:#888;">' + n.rssi + ' dBm</span>';
          div.onclick = () => { document.getElementById('ssidInput').value = n.ssid; };
          list.appendChild(div);
        });
      })
      .catch(() => {
        list.innerHTML = '<div style="padding:10px;color:#ff5252;text-align:center;">Fehler beim Scannen.</div>';
      });
  }

  function enableStandalone() {
    document.querySelector('.auto-btn').innerText = 'Starte Autark-Modus...';
    fetch('/standalone')
      .then(() => { setTimeout(() => { location.reload(); }, 1800); })
      .catch(() => { setTimeout(() => { location.reload(); }, 1800); });
  }

  window.onload = scanWifi;
</script>
</body>
</html>
)rawliteral";

void handleStandalone() {
  sendCorsHeaders();
  server.send(200, "application/json", "{\"status\":\"standalone\"}");
  delay(200);
  if (!standaloneMode) {
    startStandaloneMode();
  }
}


const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="de">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>ESP32 3D Hybrid Raum-Radar V2</title>
<style>
  body { font-family: 'Segoe UI', sans-serif; background-color: #121212; color: #eee; margin: 0; padding: 12px; text-align: center; }
  h2 { margin: 4px 0 8px 0; color: #00e5ff; font-size: 1.25em; }
  .toolbar, .settings-bar, .height-bar { display: flex; flex-wrap: wrap; justify-content: center; gap: 6px; margin-bottom: 8px; background: #1e1e1e; padding: 8px; border-radius: 8px; border: 1px solid #333; max-width: 1240px; margin-left: auto; margin-right: auto; align-items: center; }
  .height-bar { background: #17202a; border-color: #2c3e50; font-size: 0.82em; padding: 6px 8px; }
  .height-bar input[type="number"] { width: 46px; background: #111; color: #00e5ff; border: 1px solid #444; border-radius: 4px; padding: 2px 4px; text-align: center; font-weight: bold; }
  .height-bar label { display: flex; align-items: center; gap: 3px; }
  .settings-bar { background: #181a1f; border-color: #2c313c; font-size: 0.85em; }
  .setting-item { display: flex; align-items: center; gap: 5px; background: #22252c; padding: 4px 8px; border-radius: 6px; border: 1px solid #343946; }
  .setting-item input[type="range"] { width: 75px; accent-color: #00e5ff; cursor: pointer; }
  .setting-item select { background: #121212; color: #00e5ff; border: 1px solid #444; border-radius: 4px; padding: 2px 4px; font-weight: bold; }
  button, select.tool-sel, label.btn { background: #2a2a2a; color: #fff; border: 1px solid #444; padding: 6px 10px; border-radius: 6px; cursor: pointer; font-weight: bold; font-size: 0.82em; transition: 0.2s; user-select: none; }
  button:hover, label.btn:hover { background: #383838; }
  button.active { background: #00e5ff; color: #000; border-color: #00e5ff; }
  button.zone-btn.active { background: #ab47bc; color: #fff; border-color: #ab47bc; }
  button.cal { background: #ff9100; color: #000; border-color: #ff9100; }
  button.pair { background: #2979ff; color: #fff; border-color: #2979ff; }
  button.pair.scanning { background: #00e5ff; color: #000; animation: pulseBtn 1s infinite; }
  button.save { background: #00c853; color: #000; border-color: #00c853; }
  button.danger { background: #d50000; color: #fff; border-color: #d50000; }
  button.audio-on { background: #aa00ff; color: #fff; border-color: #aa00ff; }
  button.view3d-on { background: #00bfa5; color: #000; border-color: #00bfa5; }
  @keyframes pulseBtn { 0% { opacity: 1; } 50% { opacity: 0.5; } 100% { opacity: 1; } }
  input[type="file"] { display: none; }
  .status-bar { display: flex; flex-wrap: wrap; justify-content: space-around; align-items: center; max-width: 1240px; margin: 0 auto 8px auto; background: #1e1e1e; padding: 8px 12px; border-radius: 8px; border: 1px solid #333; font-size: 0.9em; gap: 8px; }
  .status-bar.alarm { border-color: #ff1744; background: #2a1015; }
  .status-bar.calib { border-color: #00e5ff; background: #0d2b36; }
  .badge { padding: 3px 8px; border-radius: 5px; font-weight: bold; font-size: 0.85em; background: #331515; color: #ff5252; margin-right: 4px; cursor: pointer; user-select: none; }
  .badge.ok { background: #103320; color: #00e676; }
  .badge.esp { background: #0d2b36; color: #00e5ff; border: 1px solid #00838f; }
  .badge.muted { opacity: 0.38; text-decoration: line-through; background: #222; color: #888; }
  #canvas-wrap { position: relative; display: inline-block; max-width: 100%; border: 2px solid #444; border-radius: 8px; overflow: hidden; box-shadow: 0 4px 20px rgba(0,0,0,0.6); background: #181818; }
  canvas { display: block; max-width: 100%; height: auto; cursor: crosshair; touch-action: none; }
  .hint { font-size: 0.82em; color: #aaa; margin-bottom: 6px; }
  .legend { display: flex; flex-wrap: wrap; justify-content: center; gap: 14px; font-size: 0.8em; color: #bbb; margin-top: 6px; }
  .legend span { display: flex; align-items: center; gap: 5px; }
  .main-stage { display: flex; flex-wrap: wrap; justify-content: center; align-items: flex-start; gap: 10px; max-width: 1750px; margin: 0 auto 8px auto; }
  .side-panel { width: 228px; flex-shrink: 0; display: flex; flex-direction: column; gap: 8px; text-align: left; }
  .side-panel .status-bar { flex-direction: column; align-items: stretch; margin: 0; width: 100%; box-sizing: border-box; text-align: left; }
  .side-panel .height-bar { flex-direction: column; align-items: stretch; margin: 0; width: 100%; box-sizing: border-box; gap: 6px; }
  .side-panel .height-bar label { justify-content: space-between; width: 100%; }
  .side-panel .height-bar select { width: auto; margin-top: 2px; }
  .side-panel .height-bar select#hm3dMode { width: 100%; }
  .side-panel #satBadges { display: flex; flex-direction: column; gap: 4px; max-height: 310px; overflow-y: auto; }
  .side-panel .badge { margin-right: 0; display: block; text-align: center; }
  @media (max-width: 1350px) {
    .side-panel { width: 100%; max-width: 1240px; flex-direction: row; flex-wrap: wrap; }
    .side-panel .status-bar, .side-panel .height-bar { flex-direction: row; }
  }
  .dot { width: 11px; height: 11px; border-radius: 50%; display: inline-block; }
  .line-sym { width: 18px; height: 4px; display: inline-block; }
  #ctxMenu { display: none; position: fixed; z-index: 9999; background: #1e222a; border: 1px solid #00e5ff; border-radius: 8px; box-shadow: 0 6px 20px rgba(0,0,0,0.75); min-width: 195px; text-align: left; overflow: hidden; font-size: 0.85em; }
  .ctx-title { padding: 8px 12px; background: #14171d; color: #4fc3f7; font-weight: bold; border-bottom: 1px solid #333; }
  .ctx-item { padding: 9px 14px; color: #eee; cursor: pointer; display: flex; align-items: center; gap: 8px; }
  .ctx-item:hover { background: #2979ff; color: #fff; }
</style>
</head>
<body>
  <h2>ESP32 3D Hybrid Raum-Radar V2 (3D-Raycasting + Oszilloskop + Raumzonen)</h2>

  <div class="toolbar">
    <select id="sizeSel" class="tool-sel" onchange="updateCanvasSize()">
      <option value="900x600">Karte: Klein (900x600)</option>
      <option value="1240x840" selected>Karte: Standard (1240x840)</option>
      <option value="1600x1050">Karte: Gross (1600x1050)</option>
      <option value="2000x1300">Karte: Riesig (2000x1300)</option>
    </select>
        <select id="floorSel" class="tool-sel" onchange="changeFloor(this.value)" title="Aktive Etage waehlen">
      <option value="-1">Etage: UG (-1)</option>
      <option value="0" selected>Etage: EG (0)</option>
      <option value="1">Etage: OG (1)</option>
      <option value="2">Etage: DG (2)</option>
    </select>
    <button onclick="changeZoom(-0.1)">[-]</button>
    <button id="btnZoomReset" onclick="resetZoom()">100%</button>
    <button onclick="changeZoom(0.1)">[+]</button>

    <button id="btn3D" onclick="toggle3D()">[3D] Ansicht: AUS</button>

    <select id="placeSel" class="tool-sel" onchange="changePlaceTarget(this.value)">
      <option value="probe">Geraet platzieren: Aus</option>
      <option value="router">Haupt-Router setzen</option>
      <option value="esp1">Haupt-ESP32 setzen</option>
      <option value="esp2" id="optEsp2">Sat 1 setzen</option>
      <option value="esp3" id="optEsp3">Sat 2 setzen</option>
      <option value="esp4" id="optEsp4">Sat 3 setzen</option>
      <option value="esp5" id="optEsp5">Sat 4 setzen</option>
      <option value="esp6" id="optEsp6">Sat 5 setzen</option>
      <option value="esp7" id="optEsp7">Sat 6 setzen</option>
      <option value="esp8" id="optEsp8">Sat 7 setzen</option>
      <option value="esp9" id="optEsp9">Sat 8 setzen</option>
    </select>

          <select id="buildSel" class="tool-sel" onchange="selectBuildPreset(this.value)">
      <option value="">+ Wand / Moebel waehlen...</option>
      <optgroup label="--- Waende & Oeffnungen ---">
        <option value="w_wall">[/] Wand (-6 dB)</option>
        <option value="w_thick">[#] Betonwand (-13 dB)</option>
        <option value="w_window">[=] Fenster (-2 dB)</option>
        <option value="w_balcony">[B] Balkontuer (-3 dB)</option>
        <option value="w_door">[|] Tuer geschl. (-4 dB)</option>
        <option value="w_door_open">[\] Tuer offen (-1 dB)</option>
      </optgroup>
      <optgroup label="--- Moebelstuecke ---">
        <option value="f_desk">Schreibtisch (160x80, H:75cm)</option>
        <option value="f_dining">Esstisch (180x90, H:75cm)</option>
        <option value="f_coffeetable">Couchtisch (110x60, H:45cm)</option>
        <option value="f_couch">Couch 3-Sitzer (220x95, H:45cm)</option>
        <option value="f_couch_l">Eckcouch L-Form (260x180, H:45cm)</option>
        <option value="f_bed">Doppelbett (200x180, H:55cm)</option>
        <option value="f_wardrobe">Kleiderschrank (200x60, H:210cm)</option>
        <option value="f_shelf">Buecherregal (120x40, H:180cm)</option>
        <option value="f_custom">Freies Rechteck ziehen</option>
      </optgroup>
    </select>

    <button id="btnZone" class="zone-btn" onclick="setMode('zone')">[Z] Raumzone</button>

    <button id="btnRotate" onclick="rotateSelectedFurn()" title="Ausgewaehltes Moebel um 90 Grad drehen">[R] Drehen</button>
    <input type="number" id="furnAngleInput" min="0" max="359" value="0" style="width:48px;background:#121212;color:#00e5ff;border:1px solid #444;border-radius:4px;padding:3px;" onchange="setSelectedFurnAngle(this.value)">
        <label class="btn">[Bild] Grundriss<input type="file" id="bgInput" accept="image/*" onchange="loadBgImage(event)"></label>
    <button id="btnPair" class="pair" onclick="startPairing()">+ ESP32 anlernen</button>
    <button class="pair" style="background:#00897b;" onclick="scanRoutersNow()">Router-Scan</button>
    <button class="pair" style="background:#00acc1;" onclick="autoPositionRouters()">[Auto] Router-Pos</button>
    <button class="cal" onclick="calibrateSensor()">[K] Kalibrieren</button>
    <button id="btnAudio" onclick="toggleAudio()">[Ton] Aus</button>
    <button onclick="undoLastElement()" title="Letztes Element rueckgaengig (Strg+Z)">[&larr;] Zurueck</button>
    <button class="save" onclick="saveLayout()">[S] Speichern</button>
    <button class="save" onclick="exportLayout()">[Ex] Export</button>
    <label class="btn">[Im] Import<input type="file" id="importInput" accept=".json" onchange="importLayout(event)"></label>
    <button onclick="toggleSettingsBar()" title="Filter-Leiste ein-/ausklappen">[Filter]</button>
    <button onclick="configureWebhook()" style="background:#5e35b1;" title="Smart-Home Webhook URL (z.B. Home Assistant)">[Webhook]</button>
    <button class="danger" onclick="clearElements()">[Neu]</button>
    <button class="danger" style="background:#555;" onclick="resetAllSats()">Sats loeschen</button>
    <button class="danger" style="background:#444;" onclick="resetWifi()">WLAN Reset</button>
  </div>

  <div class="settings-bar" id="settingsBar">
    <div class="setting-item"><span>Schwelle:</span><input type="range" id="threshSlider" min="0.5" max="8.0" step="0.1" value="2.2" oninput="updateSettings()"><strong id="threshVal">2.2</strong></div>
    <div class="setting-item"><span>Verzoegerung:</span><input type="range" id="debounceSlider" min="1" max="10" step="1" value="3" oninput="updateSettings()"><strong id="debounceVal">3</strong></div>
    <div class="setting-item"><span>Router-Leistung:</span><input type="range" id="powerSlider" min="70" max="130" step="5" value="100" oninput="updateSettings()"><strong id="powerVal">100%</strong></div>
    <div class="setting-item"><span>Massstab:</span><select id="scaleSelect" onchange="updateSettings()"><option value="15">15 cm/K</option><option value="25" selected>25 cm/K</option><option value="50">50 cm/K</option><option value="100">100 cm/K</option></select></div>
    <div class="setting-item"><span>Glaettung:</span><input type="range" id="smoothSlider" min="10" max="90" step="5" value="45" oninput="updateSettings()"><strong id="smoothVal">45%</strong></div>
    <div class="setting-item"><span>Ortung:</span><input type="range" id="precSlider" min="1" max="3" step="1" value="2" oninput="updateSettings()"><strong id="precVal">Mittel</strong></div>
  </div>
  <div class="hint" id="modeHint">2D-Modus: Rechtsklick auf Router (Ein/Aus) oder Moebel/Zonen (Drehen/Loeschen). Strg+Z = Rueckgaengig.</div>

  <div class="main-stage">
    <!-- LINKE SEITENLEISTE: SIGNAL, OSZILLOSKOP, ZONE & ROUTER -->
    <div class="side-panel">
      <div class="status-bar" id="statusBar">
        <div>Status: <span id="statusBadge" class="badge ok" style="margin-top:4px;">RUHIG</span></div>
        <div>Haupt-Signal: <strong id="rssiVal">--</strong> dBm</div>
        <div>Bewegung: <strong id="motVal">0.00</strong></div>
        <canvas id="scopeCanvas" width="204" height="58" style="width:100%; height:58px; background:#11141a; border:1px solid #2c313c; border-radius:6px; margin:2px 0;"></canvas>
        <div>Etage: <strong id="floorVal" style="color:#4fc3f7;">EG (0)</strong> | Zone: <strong id="zoneVal" style="color:#ce93d8;">--</strong></div>
        <div>Position (X/Y/H):<br><strong id="triPosVal" style="color:#ff5252;">--</strong></div>
        <hr style="border:0; border-top:1px solid #333; width:100%; margin:2px 0;">
        <strong style="color:#4fc3f7; font-size:0.85em;">Aktive Router / Sats:</strong>
        <div id="satBadges"></div>
      </div>
    </div>

    <!-- MITTE: DIE KARTE -->
    <div id="canvas-wrap">
      <canvas id="roomCanvas" width="1240" height="840"></canvas>
    </div>

      <!-- RECHTE SEITENLEISTE: 3D-MONTAGEHÖHEN & 3D-HEATMAP -->
    <div class="side-panel">
      <div class="height-bar">
        <strong style="color:#4fc3f7;">3D-Montagehoehen &amp; Richtung:</strong>
        <label style="color:#fff;">Deckenhöhe: <span><input type="number" id="zRoom" value="250" min="150" max="600" onchange="needsWifiRecalc=true; needs3DStaticRedraw=true;"> cm</span></label>
        <label style="color:#2979ff;">Haupt-Router: 
          <span>
            <select id="dirRouter" style="width:52px; margin-right:2px;" onchange="autoPositionRouters()">
              <option value="">Auto</option><option value="0">N</option><option value="45">NO</option>
              <option value="90">O</option><option value="135">SO</option><option value="180">S</option>
              <option value="225">SW</option><option value="270">W</option><option value="315">NW</option>
            </select>
            <input type="number" id="zRouter" value="100" min="-300" max="1000" onchange="updateHeights()"> cm
          </span>
        </label>
        <label style="color:#ff9100;">Haupt-ESP: <span><input type="number" id="zEsp1" value="80" min="-300" max="1000" onchange="updateHeights()"> cm</span></label>
        <label style="color:#00e5ff;">Sat 1 (S1): <span><select id="dirEsp2" style="width:52px; margin-right:2px;" onchange="autoPositionRouters()"><option value="">Auto</option><option value="0">N</option><option value="45">NO</option><option value="90">O</option><option value="135">SO</option><option value="180">S</option><option value="225">SW</option><option value="270">W</option><option value="315">NW</option></select><input type="number" id="zEsp2" value="150" min="-300" max="1000" onchange="updateHeights()"> cm</span></label>
        <label style="color:#00e5ff;">Sat 2 (S2): <span><select id="dirEsp3" style="width:52px; margin-right:2px;" onchange="autoPositionRouters()"><option value="">Auto</option><option value="0">N</option><option value="45">NO</option><option value="90">O</option><option value="135">SO</option><option value="180">S</option><option value="225">SW</option><option value="270">W</option><option value="315">NW</option></select><input type="number" id="zEsp3" value="150" min="-300" max="1000" onchange="updateHeights()"> cm</span></label>
        <label style="color:#00e5ff;">Sat 3 (S3): <span><select id="dirEsp4" style="width:52px; margin-right:2px;" onchange="autoPositionRouters()"><option value="">Auto</option><option value="0">N</option><option value="45">NO</option><option value="90">O</option><option value="135">SO</option><option value="180">S</option><option value="225">SW</option><option value="270">W</option><option value="315">NW</option></select><input type="number" id="zEsp4" value="150" min="-300" max="1000" onchange="updateHeights()"> cm</span></label>
        <label style="color:#00e5ff;">Sat 4 (S4): <span><select id="dirEsp5" style="width:52px; margin-right:2px;" onchange="autoPositionRouters()"><option value="">Auto</option><option value="0">N</option><option value="45">NO</option><option value="90">O</option><option value="135">SO</option><option value="180">S</option><option value="225">SW</option><option value="270">W</option><option value="315">NW</option></select><input type="number" id="zEsp5" value="150" min="-300" max="1000" onchange="updateHeights()"> cm</span></label>
        <label style="color:#00e5ff;">Sat 5 (S5): <span><select id="dirEsp6" style="width:52px; margin-right:2px;" onchange="autoPositionRouters()"><option value="">Auto</option><option value="0">N</option><option value="45">NO</option><option value="90">O</option><option value="135">SO</option><option value="180">S</option><option value="225">SW</option><option value="270">W</option><option value="315">NW</option></select><input type="number" id="zEsp6" value="150" min="-300" max="1000" onchange="updateHeights()"> cm</span></label>
        <label style="color:#00e5ff;">Sat 6 (S6): <span><select id="dirEsp7" style="width:52px; margin-right:2px;" onchange="autoPositionRouters()"><option value="">Auto</option><option value="0">N</option><option value="45">NO</option><option value="90">O</option><option value="135">SO</option><option value="180">S</option><option value="225">SW</option><option value="270">W</option><option value="315">NW</option></select><input type="number" id="zEsp7" value="150" min="-300" max="1000" onchange="updateHeights()"> cm</span></label>
        <label style="color:#00e5ff;">Sat 7 (S7): <span><select id="dirEsp8" style="width:52px; margin-right:2px;" onchange="autoPositionRouters()"><option value="">Auto</option><option value="0">N</option><option value="45">NO</option><option value="90">O</option><option value="135">SO</option><option value="180">S</option><option value="225">SW</option><option value="270">W</option><option value="315">NW</option></select><input type="number" id="zEsp8" value="150" min="-300" max="1000" onchange="updateHeights()"> cm</span></label>
        <label style="color:#00e5ff;">Sat 8 (S8): <span><select id="dirEsp9" style="width:52px; margin-right:2px;" onchange="autoPositionRouters()"><option value="">Auto</option><option value="0">N</option><option value="45">NO</option><option value="90">O</option><option value="135">SO</option><option value="180">S</option><option value="225">SW</option><option value="270">W</option><option value="315">NW</option></select><input type="number" id="zEsp9" value="150" min="-300" max="1000" onchange="updateHeights()"> cm</span></label>


        <hr style="border:0; border-top:1px solid #2c3e50; width:100%; margin:2px 0;">
        <strong style="color:#00e676;">3D-Heatmap & Strahlen:</strong>
        <select id="hm3dMode" onchange="needsWifiRecalc=true; needs3DStaticRedraw=true;">
          <option value="rays" selected>3D-Strahlen (Raycasting)</option>
          <option value="vol">3D-Volumen (Wolke)</option>
          <option value="slice">Schnittebene (Z)</option>
          <option value="off">Aus</option>
        </select>
        <label style="color:#00e676;">Strahlen: <span id="hmRayVal">48</span></label>
        <input type="range" id="hmRayCount" min="16" max="96" step="8" value="48" style="width:100%;" oninput="document.getElementById('hmRayVal').innerText=this.value; needsWifiRecalc=true; needs3DStaticRedraw=true;">

        <label style="color:#00e676;">Nebel: <span><span id="hmFogVal">9</span>%</span></label>
        <input type="range" id="hmFogAlpha" min="2" max="25" step="1" value="9" style="width:100%;" oninput="document.getElementById('hmFogVal').innerText=this.value; needsWifiRecalc=true; needs3DStaticRedraw=true;">

        <label style="color:#00e676;">Schnitt-Z: <span><span id="hmZVal">100</span> cm</span></label>
        <input type="range" id="hmSliceZ" min="10" max="250" value="100" style="width:100%;" oninput="document.getElementById('hmZVal').innerText=this.value; needsWifiRecalc=true; needs3DStaticRedraw=true;">
        <label style="color:#cfd8dc;">Wand-Deckkraft: <span><span id="wallAlphaVal">35</span>%</span></label>
        <input type="range" id="wallAlphaSlider" min="10" max="100" step="5" value="35" style="width:100%;" oninput="document.getElementById('wallAlphaVal').innerText=this.value; needs3DStaticRedraw=true;">

      </div>
    </div>
  </div>

  <div class="legend">
    <span><i class="dot" style="background:#2979ff;"></i> Haupt-Router</span>
    <span><i class="dot" style="background:#ff9100;"></i> Haupt-ESP32</span>
    <span><i class="dot" style="background:#00e5ff;"></i> ESP32-Satellit (E1-E8)</span>
    <span><i class="dot" style="background:#00e676;"></i> Auto-Router (R1-R8)</span>
    <span><i class="line-sym" style="background:#fff; height:5px;"></i> Beton</span>
    <span><i class="line-sym" style="background:#29b6f6;"></i> Fenster</span>
    <span><i class="line-sym" style="background:#00e5ff;"></i> Balkon</span>
    <span><i class="line-sym" style="background:#ffb300;"></i> Tuer</span>
    <span><i class="line-sym" style="background:#8d6e63; height:6px;"></i> Moebel</span>
    <span><i class="line-sym" style="background:#ab47bc; height:6px;"></i> Raumzone</span>
    <span><i class="dot" style="background:#ff1744;"></i> 3D-Bewegung</span>
  </div>

  <div id="ctxMenu">
    <div class="ctx-title" id="ctxTitle">Aktion</div>
    <div class="ctx-item" id="ctxBtnOn" onclick="setRouterStateFromMenu(true)">[AN] Router einschalten</div>
    <div class="ctx-item" id="ctxBtnOff" onclick="setRouterStateFromMenu(false)">[AUS] Router ausschalten</div>
    <div class="ctx-item" id="ctxBtnRot" onclick="furnActionFromMenu('rot')" style="display:none;">[R] Moebel +90° drehen</div>
    <div class="ctx-item" id="ctxBtnDel" onclick="furnActionFromMenu('del')" style="display:none; color:#ff5252;">[X] Element loeschen</div>
  </div>
<script>
  const canvas = document.getElementById('roomCanvas');
  const ctx = canvas.getContext('2d');
  const bg3dCanvas = document.createElement('canvas');
  bg3dCanvas.width = 1240; bg3dCanvas.height = 840;
  const bg3dCtx = bg3dCanvas.getContext('2d');
  let needs3DStaticRedraw = true;

  let MARGIN_L = 42, MARGIN_T = 32, MARGIN_R = 18, MARGIN_B = 18;
  let MAP_W = canvas.width - MARGIN_L - MARGIN_R;
  let MAP_H = canvas.height - MARGIN_T - MARGIN_B;

  const wifiCanvas = document.createElement('canvas');
  wifiCanvas.width = MAP_W; wifiCanvas.height = MAP_H;
  const wifiCtx = wifiCanvas.getContext('2d');
  let needsWifiRecalc = true;

  let is3DMode = false;
  let rotZ3D = -0.65;
  let tilt3D = 0.58;
  let zoom3D = 1.0;
    let isOrbiting = false;
  let isPanning3D = false;
  let panX3D = 0, panY3D = 0;
  let panDragged3D = false;
  let orbitLastX = 0, orbitLastY = 0;

  function toggleSettingsBar() {
    const sb = document.getElementById('settingsBar');
    if (sb) sb.style.display = (sb.style.display === 'none') ? 'flex' : 'none';
  }

  function toggle3D() {
    is3DMode = !is3DMode;
    const btn = document.getElementById('btn3D');
    if (is3DMode) {
      btn.innerText = '[3D] Ansicht: AN';
      btn.classList.add('view3d-on');
      document.getElementById('btnZoomReset').innerText = Math.round(zoom3D * 100) + '%';
      document.getElementById('modeHint').innerText = '3D-Modus: Links ziehen = Drehen | Rechts ziehen = Verschieben | Mausrad = Zoom | Rechtsklick (kurz) auf Router = Ein/Aus.';
      needs3DStaticRedraw = true;
    } else {
      btn.innerText = '[3D] Ansicht: AUS';
      btn.classList.remove('view3d-on');
      document.getElementById('btnZoomReset').innerText = Math.round(zoomLevel * 100) + '%';
      document.getElementById('modeHint').innerText = '2D-Modus: Rechtsklick auf Router (Ein/Aus) oder Moebel/Zonen (Drehen/Loeschen).';
    }
  }

  function project3D(x, y, z) {
    const cx = MAP_W / 2, cy = MAP_H / 2;
    const dx = x - cx, dy = y - cy;
    const cosZ = Math.cos(rotZ3D), sinZ = Math.sin(rotZ3D);
    const rx = dx * cosZ - dy * sinZ;
    const ry = dx * sinZ + dy * cosZ;
    const zPx = (z || 0) * (GRID_SIZE / cmPerGrid);
    const baseScale = Math.min(canvas.width / (MAP_W * 1.25), canvas.height / (MAP_H * 1.25));
    const scale = baseScale * zoom3D;
    const screenX = canvas.width / 2 + panX3D + rx * scale;
    const screenY = canvas.height / 2 + 40 + panY3D + (ry * Math.sin(tilt3D) - zPx * Math.cos(tilt3D)) * scale;
    return { x: screenX, y: screenY };
  }


  function dist3D(p1, p2) {
    const scale = GRID_SIZE / cmPerGrid;
    const dz = ((p2.z || 0) - (p1.z || 0)) * scale;
    return Math.hypot(p2.x - p1.x, p2.y - p1.y, dz);
  }

  let mainRouterDisabled = false;
  let disabledSats = {};

  function toggleRouterActive(id) {
    if (id === 1) {
      mainRouterDisabled = !mainRouterDisabled;
    } else {
      disabledSats[id] = !disabledSats[id];
      if (disabledSats[id]) satStates[id].hits = 0;
    }
    const bc = document.getElementById('satBadges');
    if (bc) delete bc.dataset.lastHtml;
    needs3DStaticRedraw = true;
    needsWifiRecalc = true;
    recalcWifiHeatmap();
    if (typeof recalcHeatmap3D === 'function') recalcHeatmap3D();
  }
  let ctxTargetId = null;
  let ctxTargetFurnIdx = -1;

  function setRouterStateFromMenu(enable) {
    if (ctxTargetId === null) return;
    if (ctxTargetId === 1) {
      mainRouterDisabled = !enable;
    } else {
      disabledSats[ctxTargetId] = !enable;
      if (!enable) satStates[ctxTargetId].hits = 0;
    }
    const bc = document.getElementById('satBadges');
    if (bc) delete bc.dataset.lastHtml;
    needs3DStaticRedraw = true;
    needsWifiRecalc = true;
    recalcWifiHeatmap();
    if (typeof recalcHeatmap3D === 'function') recalcHeatmap3D();

    const name = (ctxTargetId === 1) ? mainRouterName : (satStates[ctxTargetId].name || ('Sat ' + (ctxTargetId - 1)));
    document.getElementById('modeHint').innerText = name + (enable ? ' eingeschaltet – Heatmap aktualisiert!' : ' ausgeschaltet – aus Heatmap entfernt!');
    document.getElementById('ctxMenu').style.display = 'none';
    ctxTargetId = null;
  }

  function furnActionFromMenu(action) {
    if (ctxTargetFurnIdx < 0 || ctxTargetFurnIdx >= elements.length) return;
    selectedFurnIdx = ctxTargetFurnIdx;
    if (action === 'rot') {
      rotateSelectedFurn();
    } else if (action === 'del') {
      const fName = elements[ctxTargetFurnIdx].label || 'Element';
      elements.splice(ctxTargetFurnIdx, 1);
      selectedFurnIdx = -1;
      document.getElementById('modeHint').innerText = fName + ' geloescht!';
    }
    needsWifiRecalc = true;
    needs3DStaticRedraw = true;
    document.getElementById('ctxMenu').style.display = 'none';
    ctxTargetFurnIdx = -1;
  }

  canvas.addEventListener('contextmenu', function(e) {
    e.preventDefault();
    if (panDragged3D) { panDragged3D = false; return; }
    const menu = document.getElementById('ctxMenu');
    const rect = canvas.getBoundingClientRect();
    const clickX = (e.clientX - rect.left) * (canvas.width / rect.width);
    const clickY = (e.clientY - rect.top) * (canvas.height / rect.height);
    const mapX = clickX - MARGIN_L;
    const mapY = clickY - MARGIN_T;

    ctxTargetId = null;
    ctxTargetFurnIdx = -1;

    // 1. Zuerst prüfen, ob ein Router angeklickt wurde (in 2D oder 3D)
    let hitId = null;
    const rPt = is3DMode ? project3D(routerPos.x, routerPos.y, routerPos.z || 100) : { x: mapX, y: mapY };
    const rTarget = is3DMode ? { x: clickX, y: clickY } : routerPos;
    if (Math.hypot(rPt.x - rTarget.x, rPt.y - rTarget.y) <= 22) hitId = 1;

    if (!hitId) {
      for (let id = 2; id <= 9; id++) {
        if (!satStates[id].paired) continue;
        const sp = satPositions[id];
        const sPt = is3DMode ? project3D(sp.x, sp.y, sp.z || 150) : { x: mapX, y: mapY };
        const sTarget = is3DMode ? { x: clickX, y: clickY } : sp;
        if (Math.hypot(sPt.x - sTarget.x, sPt.y - sTarget.y) <= 22) {
          hitId = id;
          break;
        }
      }
    }

    if (hitId !== null) {
      ctxTargetId = hitId;
      const isOff = (hitId === 1) ? mainRouterDisabled : !!disabledSats[hitId];
      document.getElementById('ctxTitle').innerText = (hitId === 1) ? mainRouterName : (satStates[hitId].name || ('Sat ' + (hitId - 1)));
      document.getElementById('ctxBtnOn').style.display = 'flex';
      document.getElementById('ctxBtnOff').style.display = 'flex';
      document.getElementById('ctxBtnOn').style.opacity = isOff ? '1.0' : '0.45';
      document.getElementById('ctxBtnOff').style.opacity = !isOff ? '1.0' : '0.45';
      document.getElementById('ctxBtnRot').style.display = 'none';
      document.getElementById('ctxBtnDel').style.display = 'none';
      menu.style.left = Math.min(window.innerWidth - 205, e.clientX) + 'px';
      menu.style.top = Math.min(window.innerHeight - 110, e.clientY) + 'px';
      menu.style.display = 'block';
      return;
    }

    // 2. Falls kein Router getroffen wurde: In 2D prüfen, ob ein Möbelstück oder eine Raumzone angeklickt wurde
    if (!is3DMode && mapX >= 0 && mapX <= MAP_W && mapY >= 0 && mapY <= MAP_H) {
      const fIdx = findBoxElementAt(mapX, mapY);
      if (fIdx !== -1) {
        ctxTargetFurnIdx = fIdx;
        selectedFurnIdx = fIdx;
        const isZone = (elements[fIdx].type === 'zone');
        document.getElementById('ctxTitle').innerText = elements[fIdx].label || (isZone ? 'Raumzone' : 'Moebelstueck');
        document.getElementById('ctxBtnOn').style.display = 'none';
        document.getElementById('ctxBtnOff').style.display = 'none';
        document.getElementById('ctxBtnRot').style.display = isZone ? 'none' : 'flex';
        document.getElementById('ctxBtnDel').style.display = 'flex';
        menu.style.left = Math.min(window.innerWidth - 205, e.clientX) + 'px';
        menu.style.top = Math.min(window.innerHeight - 110, e.clientY) + 'px';
        menu.style.display = 'block';
        return;
      }
    }

    menu.style.display = 'none';
  });

  window.addEventListener('pointerdown', function(e) {
    const menu = document.getElementById('ctxMenu');
    if (menu && !menu.contains(e.target)) menu.style.display = 'none';
  });

    function updateHeights() {
    const zr = parseInt(document.getElementById('zRouter').value);
    routerPos.z = isNaN(zr) ? 100 : zr;
    const ze = parseInt(document.getElementById('zEsp1').value);
    esp1Pos.z = isNaN(ze) ? 80 : ze;
    for (let id = 2; id <= 9; id++) {
      const el = document.getElementById('zEsp' + id);
      if (el) {
        const zs = parseInt(el.value);
        satPositions[id].z = isNaN(zs) ? 150 : zs;
      }
    }
    needsWifiRecalc = true;
    needs3DStaticRedraw = true;
  }


  function updateCanvasSize() {
    const val = document.getElementById('sizeSel').value || '1240x840';
    const parts = val.split('x');
    const w = parseInt(parts[0]) || 1240;
    const h = parseInt(parts[1]) || 840;
    canvas.width = w;
    canvas.height = h;
    MAP_W = Math.max(200, canvas.width - MARGIN_L - MARGIN_R);
    MAP_H = Math.max(200, canvas.height - MARGIN_T - MARGIN_B);
    wifiCanvas.width = MAP_W; wifiCanvas.height = MAP_H;
    bg3dCanvas.width = canvas.width; bg3dCanvas.height = canvas.height;
    needsWifiRecalc = true;
    needs3DStaticRedraw = true;
  }

  let zoomLevel = 1.0;
  function changeZoom(delta) {
    if (is3DMode) {
      zoom3D = Math.max(0.4, Math.min(3.0, parseFloat((zoom3D + delta).toFixed(2))));
      document.getElementById('btnZoomReset').innerText = Math.round(zoom3D * 100) + '%';
      needs3DStaticRedraw = true;
      return;
    }
    zoomLevel = Math.max(0.6, Math.min(2.0, parseFloat((zoomLevel + delta).toFixed(1)))); applyZoom();
  }
    function resetZoom() {
    if (is3DMode) { zoom3D = 1.0; panX3D = 0; panY3D = 0; document.getElementById('btnZoomReset').innerText = '100%'; needs3DStaticRedraw = true; return; }
    zoomLevel = 1.0; applyZoom();
  }
  function applyZoom() { canvas.style.width = Math.round(canvas.width * zoomLevel) + 'px'; document.getElementById('btnZoomReset').innerText = Math.round(zoomLevel * 100) + '%'; }
    let currentFloor = 0; // -1 = UG, 0 = EG, 1 = OG, 2 = DG
  const FLOOR_NAMES = { '-1': 'UG (-1)', '0': 'EG (0)', '1': 'OG (1)', '2': 'DG (2)' };

  function getFloorFromZ(zCm) {
    const h = parseInt(document.getElementById('zRoom') ? document.getElementById('zRoom').value : 250) || 250;
    return Math.floor((zCm || 0) / h);
  }

  function changeFloor(val) {
    currentFloor = parseInt(val) || 0;
    const fEl = document.getElementById('floorVal');
    if (fEl) fEl.innerText = FLOOR_NAMES[String(currentFloor)] || ('Etage ' + currentFloor);
    needsWifiRecalc = true;
    needs3DStaticRedraw = true;
    document.getElementById('modeHint').innerText = 'Aktive Etage: ' + (FLOOR_NAMES[String(currentFloor)] || currentFloor) + ' – neue Waende/Moebel/Zonen gehoeren zu dieser Etage.';
  }

  let mode = 'probe';
  let routerPos = { x: 150, y: 150, z: 100 };
  let esp1Pos = { x: 600, y: 400, z: 80 };
  let satPositions = {
    2: { x: 600, y: 150, z: 150 }, 3: { x: 150, y: 400, z: 150 },
    4: { x: 380, y: 120, z: 150 }, 5: { x: 380, y: 450, z: 150 },
    6: { x: 800, y: 150, z: 150 }, 7: { x: 800, y: 400, z: 150 },
    8: { x: 250, y: 280, z: 150 }, 9: { x: 700, y: 280, z: 150 }
  };

  let elements = [];
  let bgImage = null;
  let isDrawing = false, startPos = null, currentPos = null;
  let activeFurnPreset = null, selectedFurnIdx = -1, isDraggingFurn = false, dragOffset = { x: 0, y: 0 };

  const FURN_PRESETS = {
    desk:        { w: 160, d: 80,  h: 75,  loss: 2.5, label: 'Schreibtisch' },
    dining:      { w: 180, d: 90,  h: 75,  loss: 2.5, label: 'Esstisch' },
    coffeetable: { w: 110, d: 60,  h: 45,  loss: 1.5, label: 'Couchtisch' },
    couch:       { w: 220, d: 95,  h: 45,  loss: 3.5, label: 'Couch' },
    couch_l:     { w: 260, d: 180, h: 45,  loss: 4.0, label: 'Eckcouch' },
    bed:         { w: 200, d: 180, h: 55,  loss: 3.5, label: 'Bett' },
    wardrobe:    { w: 200, d: 60,  h: 210, loss: 5.5, label: 'Schrank' },
    shelf:       { w: 120, d: 40,  h: 180, loss: 4.5, label: 'Regal' }
  };

  let liveRssi = -55, mainRouterName = 'Haupt-Router', smoothMot1 = 0, drop1 = 0, hits1 = 0;
  let satStates = {};
  for (let id = 2; id <= 9; id++) {
   satStates[id] = { isEsp: true, name: 'Sat ' + (id - 1), paired: false, online: false, rssi: -65, motion: 0, drop: 0, dRssi: -60, dMot: 0, smoothMot: 0, hits: 0, peerRssi: [] }; 
  }

  let threshold = 2.2, requiredHits = 3, txPowerScale = 1.0, cmPerGrid = 25, smoothing = 0.45, precisionLevel = 2;
  let spotPos = { x: 375, y: 275, z: 100 }, spotAlpha = 0.0, motionTrail = [], pulsePhase = 0;
  let isCalibrating = false, calibEndTime = 0, calibDrop1Offset = 0, calibSatDropOffsets = {};
  for (let id = 2; id <= 9; id++) calibSatDropOffsets[id] = 0;

  let hoverPos = null, audioEnabled = false, audioCtx = null, lastBeepTime = 0;
  let lastTriggeredZone = '', lastWebhookClientCall = 0;
  const GRID_SIZE = 25;

  function pxToCm(px) { return Math.round((px / GRID_SIZE) * cmPerGrid); }
  function cmToPx(cm) { return (cm / cmPerGrid) * GRID_SIZE; }
  function snapToGrid(val) { return Math.round(val / GRID_SIZE) * GRID_SIZE; }

  function updateSettings() {
    threshold = parseFloat(document.getElementById('threshSlider').value);
    requiredHits = parseInt(document.getElementById('debounceSlider').value);
    txPowerScale = parseInt(document.getElementById('powerSlider').value) / 100.0;
    cmPerGrid = parseInt(document.getElementById('scaleSelect').value);
    smoothing = parseInt(document.getElementById('smoothSlider').value) / 100.0;
    precisionLevel = parseInt(document.getElementById('precSlider').value);
    document.getElementById('threshVal').innerText = threshold.toFixed(1);
    document.getElementById('debounceVal').innerText = requiredHits;
    document.getElementById('powerVal').innerText = Math.round(txPowerScale * 100) + '%';
    document.getElementById('smoothVal').innerText = Math.round(smoothing * 100) + '%';
    document.getElementById('precVal').innerText = precisionLevel === 1 ? 'Niedrig' : (precisionLevel === 2 ? 'Mittel' : 'Hoch');
    needsWifiRecalc = true;
    needs3DStaticRedraw = true;
  }

  function changePlaceTarget(val) { if (val === 'probe') setMode('probe'); else setMode(val); }

     function selectBuildPreset(val) {
    if (!val) { setMode('probe'); return; }
    if (val.startsWith('w_')) {
      const wType = val.substring(2);
      setMode(wType);
      const buildSel = document.getElementById('buildSel');
      if (buildSel) buildSel.value = val;
      const names = {
        wall: 'Wand (-6 dB)',
        thick: 'Betonwand (-13 dB)',
        window: 'Fenster (-2 dB)',
        balcony: 'Balkontuer (-3 dB)',
        door: 'Tuer geschl. (-4 dB)',
        door_open: 'Tuer offen (-1 dB)'
      };
      document.getElementById('modeHint').innerText = (names[wType] || wType) + ': Startpunkt klicken und Linie auf der Karte ziehen.';
    } else if (val.startsWith('f_')) {
      const fType = val.substring(2);
      setMode('furn');
      activeFurnPreset = fType;
      const buildSel = document.getElementById('buildSel');
      if (buildSel) buildSel.value = val;
      if (fType === 'custom') document.getElementById('modeHint').innerText = 'Moebel: Rechteck auf der Karte ziehen.';
      else document.getElementById('modeHint').innerText = FURN_PRESETS[fType].label + ': Auf der Karte klicken zum Platzieren (Rechtsklick = Drehen/Loeschen).';
    }
  }

  function setMode(newMode) {
    mode = newMode; activeFurnPreset = null; isDrawing = false; isDraggingFurn = false;
    document.querySelectorAll('.toolbar button').forEach(b => { if (b.id !== 'btnAudio' && b.id !== 'btnPair' && b.id !== 'btn3D') b.classList.remove('active'); });
    if (['probe','router','esp1','esp2','esp3','esp4','esp5','esp6','esp7','esp8','esp9'].includes(newMode)) document.getElementById('placeSel').value = newMode;
    else document.getElementById('placeSel').value = 'probe';
    
    const wallTypes = ['wall', 'thick', 'window', 'balcony', 'door', 'door_open'];
    const buildSel = document.getElementById('buildSel');
    if (buildSel && !wallTypes.includes(newMode) && newMode !== 'furn') {
      buildSel.value = '';
    }

    if (newMode === 'btnZone' || newMode === 'zone') {
      const bz = document.getElementById('btnZone');
      if (bz) bz.classList.add('active');
      document.getElementById('modeHint').innerText = 'Raumzone: Rechteck auf der Karte ziehen und Namen vergeben (z.B. Schreibtisch, Couch, Bett).';
    }
    if (is3DMode) toggle3D();
    needsWifiRecalc = true;
  }


  function rotateSelectedFurn() {
    if (selectedFurnIdx < 0 || selectedFurnIdx >= elements.length) {
      document.getElementById('modeHint').innerText = 'Bitte zuerst ein Moebelstueck auf der Karte anklicken!';
      return;
    }
    const el = elements[selectedFurnIdx];
    if (el.type !== 'furn') return;
    const cx = (el.x1 + el.x2) / 2, cy = (el.y1 + el.y2) / 2;
    const w = Math.abs(el.x2 - el.x1), h = Math.abs(el.y2 - el.y1);
    el.x1 = cx - h / 2; el.x2 = cx + h / 2;
    el.y1 = cy - w / 2; el.y2 = cy + w / 2;
    el.rot = ((el.rot || 0) + 1) % 4;
    el.angleDeg = ((el.angleDeg || 0) + 90) % 360;
    const angInp = document.getElementById('furnAngleInput');
    if (angInp) angInp.value = el.angleDeg;
    needsWifiRecalc = true;
    needs3DStaticRedraw = true;
    document.getElementById('modeHint').innerText = (el.label || 'Moebel') + ' um 90 Grad gedreht.';
  }

  function setSelectedFurnAngle(degVal) {
    if (selectedFurnIdx < 0 || selectedFurnIdx >= elements.length) {
      document.getElementById('modeHint').innerText = 'Bitte zuerst ein Moebelstueck anklicken!';
      return;
    }
    const el = elements[selectedFurnIdx];
    if (el.type !== 'furn') return;
    let deg = parseFloat(degVal) || 0;
    deg = ((deg % 360) + 360) % 360;
    const newQuadrant = Math.floor(((deg + 45) % 360) / 90);
    const oldQuadrant = el.rot || 0;
    if ((newQuadrant % 2) !== (oldQuadrant % 2)) {
      const cx = (el.x1 + el.x2) / 2, cy = (el.y1 + el.y2) / 2;
      const w = Math.abs(el.x2 - el.x1), h = Math.abs(el.y2 - el.y1);
      el.x1 = cx - h / 2; el.x2 = cx + h / 2;
      el.y1 = cy - w / 2; el.y2 = cy + w / 2;
    }
    el.rot = newQuadrant;
    el.angleDeg = deg;
    needsWifiRecalc = true;
    needs3DStaticRedraw = true;
  }

    function findBoxElementAt(px, py) {
    for (let i = elements.length - 1; i >= 0; i--) {
      const el = elements[i];
      if (((el.floor !== undefined) ? el.floor : 0) !== currentFloor) continue;
      if (el.type === 'furn') {
        const minX = Math.min(el.x1, el.x2), maxX = Math.max(el.x1, el.x2);
        const minY = Math.min(el.y1, el.y2), maxY = Math.max(el.y1, el.y2);
        if (px >= minX && px <= maxX && py >= minY && py <= maxY) return i;
      }
    }
    for (let i = elements.length - 1; i >= 0; i--) {
      const el = elements[i];
      if (((el.floor !== undefined) ? el.floor : 0) !== currentFloor) continue;
      if (el.type === 'zone') {
        const minX = Math.min(el.x1, el.x2), maxX = Math.max(el.x1, el.x2);
        const minY = Math.min(el.y1, el.y2), maxY = Math.max(el.y1, el.y2);
        if (px >= minX && px <= maxX && py >= minY && py <= maxY) return i;
      }
    }
    return -1;
  }

  function detectZoneAt(px, py, pz) {
    const targetFloor = (pz !== undefined) ? getFloorFromZ(pz) : currentFloor;
    for (let i = elements.length - 1; i >= 0; i--) {
      const el = elements[i];
      const elFloor = (el.floor !== undefined) ? el.floor : 0;
      if (el.type === 'zone' && elFloor === targetFloor) {
        const minX = Math.min(el.x1, el.x2), maxX = Math.max(el.x1, el.x2);
        const minY = Math.min(el.y1, el.y2), maxY = Math.max(el.y1, el.y2);
        if (px >= minX && px <= maxX && py >= minY && py <= maxY) return el.label || 'Zone';
      }
    }
    return 'Freier Raum';
  }
  

  function toggleAudio() {
    audioEnabled = !audioEnabled;
    const btn = document.getElementById('btnAudio');
    if (audioEnabled) { if (!audioCtx) audioCtx = new (window.AudioContext || window.webkitAudioContext)(); if (audioCtx.state === 'suspended') audioCtx.resume(); btn.innerText = '[Ton] An'; btn.classList.add('audio-on'); }
    else { btn.innerText = '[Ton] Aus'; btn.classList.remove('audio-on'); }
  }
  function playBeep(intensity) {
    if (!audioEnabled || !audioCtx || Date.now() - lastBeepTime < 350) return;
    lastBeepTime = Date.now();
    const osc = audioCtx.createOscillator(), gain = audioCtx.createGain();
    osc.type = 'sine'; osc.frequency.setValueAtTime(Math.min(880, 320 + intensity * 45), audioCtx.currentTime);
    gain.gain.setValueAtTime(0.12, audioCtx.currentTime); gain.gain.exponentialRampToValueAtTime(0.001, audioCtx.currentTime + 0.14);
    osc.connect(gain); gain.connect(audioCtx.destination); osc.start(); osc.stop(audioCtx.currentTime + 0.14);
  }

  function linesIntersect(x1, y1, x2, y2, x3, y3, x4, y4) {
    const denom = (y4 - y3) * (x2 - x1) - (x4 - x3) * (y2 - y1);
    if (denom === 0) return false;
    const ua = ((x4 - x3) * (y1 - y3) - (y4 - y3) * (x1 - x3)) / denom;
    const ub = ((x2 - x1) * (y1 - y3) - (y2 - y1) * (x1 - x3)) / denom;
    return (ua >= 0 && ua <= 1 && ub >= 0 && ub <= 1);
  }
    function lineIntersectsRect(x1, y1, x2, y2, rx1, ry1, rx2, ry2) {
    const minX = Math.min(rx1, rx2), maxX = Math.max(rx1, rx2), minY = Math.min(ry1, ry2), maxY = Math.max(ry1, ry2);
    if ((x1 >= minX && x1 <= maxX && y1 >= minY && y1 <= maxY) || (x2 >= minX && x2 <= maxX && y2 >= minY && y2 <= maxY)) return true;
    return linesIntersect(x1, y1, x2, y2, minX, minY, maxX, minY) || linesIntersect(x1, y1, x2, y2, maxX, minY, maxX, maxY) || linesIntersect(x1, y1, x2, y2, maxX, maxY, minX, maxY) || linesIntersect(x1, y1, x2, y2, minX, maxY, minX, minY);
  }

  function calcWallLoss(x1, y1, x2, y2, z1, z2) {
    let loss = 0;
    const za = (z1 !== undefined) ? z1 : 100;
    const zb = (z2 !== undefined) ? z2 : 100;
    const floorA = getFloorFromZ(za);
    const floorB = getFloorFromZ(zb);

    const floorDiff = Math.abs(floorA - floorB);
    if (floorDiff > 0) loss += floorDiff * 18.0;

    const roomH = parseInt(document.getElementById('zRoom') ? document.getElementById('zRoom').value : 250) || 250;
    const minRayZ = Math.min(za, zb), maxRayZ = Math.max(za, zb);

    for (let i = 0; i < elements.length; i++) {
      const el = elements[i];
      if (el.type === 'zone') continue;
      const elFloor = (el.floor !== undefined) ? el.floor : 0;
      if (elFloor !== floorA && elFloor !== floorB) continue;

      if (el.type === 'furn') {
        const furnFloorBase = elFloor * roomH;
        const furnTop = furnFloorBase + (el.h || 75);
        if (minRayZ > furnTop || maxRayZ < furnFloorBase) continue;
        if (lineIntersectsRect(x1, y1, x2, y2, el.x1, el.y1, el.x2, el.y2)) {
          loss += (el.loss || 3.0);
        }
      } else {
        if (linesIntersect(x1, y1, x2, y2, el.x1, el.y1, el.x2, el.y2)) {
          if (el.type === 'thick') loss += 13;
          else if (el.type === 'window') loss += 2;
          else if (el.type === 'balcony') loss += 3;
          else if (el.type === 'door') loss += 4;
          else if (el.type === 'door_open') loss += 1;
          else loss += 6;
        }
      }
    }
       return loss;
  }

  function getBaseTxRssi() {
    const d = Math.max(25, dist3D(routerPos, esp1Pos));

    const wallLoss = calcWallLoss(routerPos.x, routerPos.y, esp1Pos.x, esp1Pos.y, routerPos.z, esp1Pos.z);
    return (liveRssi + 22 * Math.log10(d / 25) + wallLoss) * txPowerScale;
  }

  function getActiveTxSources() {
    let sources = [];
    if (!mainRouterDisabled) {
      sources.push({ x: routerPos.x, y: routerPos.y, z: routerPos.z || 100, txRssi: getBaseTxRssi() });
    }
    for (let id = 2; id <= 9; id++) {
      const st = satStates[id];
      if (!disabledSats[id] && st.paired && !st.isEsp && st.online) {
        const sp = satPositions[id];
        const d = Math.max(25, dist3D(sp, esp1Pos));
        const w = calcWallLoss(sp.x, sp.y, esp1Pos.x, esp1Pos.y, sp.z, esp1Pos.z);
        const estTx = ((st.rssi || -65) + 22 * Math.log10(d / 25) + w) * txPowerScale;
        sources.push({ x: sp.x, y: sp.y, z: sp.z || 150, txRssi: estTx });
      }
    }
    return sources;
  }

    function recalcWifiHeatmap() {
    const step = 12;
    const cols = Math.ceil(MAP_W / step), rows = Math.ceil(MAP_H / step);
    const imgData = wifiCtx.createImageData(cols, rows);
    const data = imgData.data;
    const sources = getActiveTxSources();
    const roomH = parseInt(document.getElementById('zRoom').value) || 250;
    const sliceZ = currentFloor * roomH + 100;

    for (let r = 0; r < rows; r++) {
      const worldY = r * step + step / 2;
      for (let c = 0; c < cols; c++) {
        const worldX = c * step + step / 2;
        let bestLocalRssi = -120;
        for (let s = 0; s < sources.length; s++) {
          const src = sources[s];
          const dist = Math.max(15, dist3D(src, { x: worldX, y: worldY, z: sliceZ }));
          const localRssi = src.txRssi - (22 * Math.log10(dist / 25)) - calcWallLoss(src.x, src.y, worldX, worldY, src.z, sliceZ);
          if (localRssi > bestLocalRssi) bestLocalRssi = localRssi;
        }
        const norm = Math.max(0, Math.min(1, (bestLocalRssi + 88) / 53));
        const idx = (r * cols + c) * 4;
        if (norm < 0.5) { data[idx] = 255; data[idx + 1] = Math.round((norm * 2) * 200); data[idx + 2] = 0; }
        else { data[idx] = Math.round((1 - (norm - 0.5) * 2) * 255); data[idx + 1] = 230; data[idx + 2] = 80; }
        data[idx + 3] = Math.round(35 + norm * 75);
      }
    }
    const tempCanvas = document.createElement('canvas');
    tempCanvas.width = cols; tempCanvas.height = rows;
    tempCanvas.getContext('2d').putImageData(imgData, 0, 0);
    wifiCtx.clearRect(0, 0, MAP_W, MAP_H);
    wifiCtx.imageSmoothingEnabled = true;
    wifiCtx.drawImage(tempCanvas, 0, 0, MAP_W, MAP_H);
    needsWifiRecalc = false;
  }

  let heatmap3DPoints = [];
  let heatmap3DRayBatches = {};

  function rssiToColor(rssi, alpha) {
    const norm = Math.max(0, Math.min(1, (rssi + 88) / 53));
    if (norm <= 0.05) return null;
    const r = norm < 0.5 ? 255 : Math.round(((1 - (norm - 0.5) * 2) * 255) / 15) * 15;
    const g = norm < 0.5 ? Math.round(((norm * 2) * 200) / 15) * 15 : 230;
    const b = norm < 0.5 ? 0 : 80;
    return r + ',' + g + ',' + b + ',' + alpha.toFixed(2);
  }

  function addRayToBatch(rgbAlpha, x1, y1, z1, x2, y2, z2) {
    if (!rgbAlpha) return;
    if (!heatmap3DRayBatches[rgbAlpha]) {
      const parts = rgbAlpha.split(',');
      const baseAlpha = parseFloat(parts[3]);
      heatmap3DRayBatches[rgbAlpha] = {
        coreCol: 'rgba(' + parts[0] + ',' + parts[1] + ',' + parts[2] + ',' + baseAlpha.toFixed(2) + ')',
        haloCol: 'rgba(' + parts[0] + ',' + parts[1] + ',' + parts[2] + ',' + (baseAlpha * 0.42).toFixed(3) + ')',
        segs: []
      };
    }
    heatmap3DRayBatches[rgbAlpha].segs.push({ x1: x1, y1: y1, z1: z1, x2: x2, y2: y2, z2: z2 });
  }

  function getSegmentIntersection(x1, y1, x2, y2, x3, y3, x4, y4) {
    const denom = (y4 - y3) * (x2 - x1) - (x4 - x3) * (y2 - y1);
    if (denom === 0) return null;
    const ua = ((x4 - x3) * (y1 - y3) - (y4 - y3) * (x1 - x3)) / denom;
    const ub = ((x2 - x1) * (y1 - y3) - (y2 - y1) * (x1 - x3)) / denom;
    if (ua >= 0 && ua <= 1 && ub >= 0 && ub <= 1) {
      return { x: x1 + ua * (x2 - x1), y: y1 + ua * (y2 - y1), t: ua };
    }
    return null;
  }

    function recalcHeatmap3D() {
    heatmap3DPoints = [];
    heatmap3DRayBatches = {};
    const mode3d = document.getElementById('hm3dMode') ? document.getElementById('hm3dMode').value : 'rays';
    if (mode3d === 'off') { needs3DStaticRedraw = true; return; }

    const sources = getActiveTxSources();
    const roomH = parseInt(document.getElementById('zRoom').value) || 250;
    const fogAlpha = (parseInt(document.getElementById('hmFogAlpha') ? document.getElementById('hmFogAlpha').value : 9) || 9) / 100.0;

    // Alle beteiligten Etagen (aus gezeichneten Elementen + aktiven Routern/ESPs) ermitteln
    const floorSet = new Set([0, currentFloor, getFloorFromZ(esp1Pos.z || 80)]);
    for (let i = 0; i < elements.length; i++) {
      floorSet.add((elements[i].floor !== undefined) ? elements[i].floor : 0);
    }
    for (let s = 0; s < sources.length; s++) {
      floorSet.add(getFloorFromZ(sources[s].z));
    }
    const allFloors = Array.from(floorSet).sort((a, b) => a - b);
    const minWorldZ = allFloors[0] * roomH + 5;
    const maxWorldZ = (allFloors[allFloors.length - 1] + 1) * roomH;

    if (mode3d === 'rays') {
      const numRays = parseInt(document.getElementById('hmRayCount') ? document.getElementById('hmRayCount').value : 48) || 48;
      const maxDist = Math.hypot(MAP_W, MAP_H);
      const stepPx = 45;

      // Zielhöhen über alle aktiven Etagen aufbauen (inkl. Etagen-Durchdringung)
      const targetZs = [];
      allFloors.forEach(fl => {
        const base = fl * roomH;
        targetZs.push(base + Math.round(roomH * 0.25));
        targetZs.push(base + Math.round(roomH * 0.72));
      });

      for (let s = 0; s < sources.length; s++) {
        const src = sources[s];
        const srcZ = (src.z !== undefined) ? src.z : 100;
        const srcFloor = getFloorFromZ(srcZ);

        for (let zi = 0; zi < targetZs.length; zi++) {
          const endZ = targetZs[zi];
          const endFloor = getFloorFromZ(endZ);
          // Strahlen in der eigenen Etage mit voller Dichte, in Nachbaretagen etwas ausgedünnt für Übersicht
          const rayStep = (srcFloor === endFloor) ? 1 : 2;

          for (let a = 0; a < numRays; a += rayStep) {
            const angle = (a / numRays) * Math.PI * 2;
            const cosA = Math.cos(angle), sinA = Math.sin(angle);
            let prevX = src.x, prevY = src.y, prevZ = srcZ;

            for (let d = stepPx; d <= maxDist; d += stepPx) {
              const curX = src.x + cosA * d;
              const curY = src.y + sinA * d;
              if (curX < 0 || curX > MAP_W || curY < 0 || curY > MAP_H) break;

              const progress = Math.min(1.0, d / (maxDist * 0.65));
              const curZ = srcZ + (endZ - srcZ) * progress;
              const curFloor = getFloorFromZ(curZ);

              let hitWall = null, hitPt = null;
              for (let w = 0; w < elements.length; w++) {
                const elFloor = (elements[w].floor !== undefined) ? elements[w].floor : 0;
                if (elFloor === curFloor && elements[w].type === 'thick') {
                  const inter = getSegmentIntersection(prevX, prevY, curX, curY, elements[w].x1, elements[w].y1, elements[w].x2, elements[w].y2);
                  if (inter && (!hitPt || inter.t < hitPt.t)) {
                    hitPt = inter;
                    hitWall = elements[w];
                  }
                }
              }

              if (hitWall && hitPt) {
                const hitZ = prevZ + (curZ - prevZ) * hitPt.t;
                const distToHit = Math.max(15, dist3D(src, { x: hitPt.x, y: hitPt.y, z: hitZ }));
                const hitRssi = src.txRssi - (22 * Math.log10(distToHit / 25)) - calcWallLoss(src.x, src.y, hitPt.x, hitPt.y, srcZ, hitZ);

                if (hitRssi > -80) {
                  const wx = hitWall.x2 - hitWall.x1, wy = hitWall.y2 - hitWall.y1;
                  const wLen = Math.hypot(wx, wy) || 1;
                  const nx = -wy / wLen, ny = wx / wLen;
                  const dot = cosA * nx + sinA * ny;
                  const refCos = cosA - 2 * dot * nx;
                  const refSin = sinA - 2 * dot * ny;
                  let rPrevX = hitPt.x, rPrevY = hitPt.y, rPrevZ = hitZ;
                  const dzStep = (endZ - srcZ) / (maxDist * 0.65 / stepPx);
                  for (let rd = stepPx; rd <= maxDist * 0.5; rd += stepPx) {
                    const rCurX = hitPt.x + refCos * rd;
                    const rCurY = hitPt.y + refSin * rd;
                    const rCurZ = Math.max(minWorldZ, Math.min(maxWorldZ, rPrevZ + dzStep));
                    if (rCurX < 0 || rCurX > MAP_W || rCurY < 0 || rCurY > MAP_H) break;
                    const refRssi = (hitRssi - 4.5) - (22 * Math.log10((distToHit + rd) / distToHit)) - calcWallLoss(hitPt.x, hitPt.y, rCurX, rCurY, hitZ, rCurZ);
                    if (refRssi < -86) break;
                    addRayToBatch(rssiToColor(refRssi, fogAlpha * 0.65), rPrevX, rPrevY, rPrevZ, rCurX, rCurY, rCurZ);
                    rPrevX = rCurX; rPrevY = rCurY; rPrevZ = rCurZ;
                  }
                }
              }

              const dist3 = Math.max(15, dist3D(src, { x: curX, y: curY, z: curZ }));
              const localRssi = src.txRssi - (22 * Math.log10(dist3 / 25)) - calcWallLoss(src.x, src.y, curX, curY, srcZ, curZ);
              if (localRssi < -86) break;
              addRayToBatch(rssiToColor(localRssi, fogAlpha), prevX, prevY, prevZ, curX, curY, curZ);
              prevX = curX; prevY = curY; prevZ = curZ;
            }
          }
        }
      }
      needs3DStaticRedraw = true;
      return;
    }

    const stepXY = 50;
    const zLevels = [];
    if (mode3d === 'slice') {
      zLevels.push((parseInt(document.getElementById('hmSliceZ').value) || 100) + currentFloor * roomH);
    } else {
      allFloors.forEach(fl => {
        const base = fl * roomH;
        zLevels.push(base + 30, base + Math.round(roomH * 0.5), base + Math.max(45, roomH - 30));
      });
    }

    for (let zi = 0; zi < zLevels.length; zi++) {
      const zCm = zLevels[zi];
      for (let wx = stepXY / 2; wx < MAP_W; wx += stepXY) {
        for (let wy = stepXY / 2; wy < MAP_H; wy += stepXY) {
          let bestLocalRssi = -120;
          for (let s = 0; s < sources.length; s++) {
            const src = sources[s];
            const dist = Math.max(15, dist3D(src, { x: wx, y: wy, z: zCm }));
            const localRssi = src.txRssi - (22 * Math.log10(dist / 25)) - calcWallLoss(src.x, src.y, wx, wy, src.z, zCm);
            if (localRssi > bestLocalRssi) bestLocalRssi = localRssi;
          }
          const norm = Math.max(0, Math.min(1, (bestLocalRssi + 88) / 53));
          if (norm > 0.08) {
            const alpha = (mode3d === 'slice') ? (0.25 + norm * 0.45) : (0.08 + norm * 0.18);
            const rgbA = rssiToColor(bestLocalRssi, alpha);
            if (rgbA) {
              heatmap3DPoints.push({
                x: wx, y: wy, z: zCm, color: 'rgba(' + rgbA + ')',
                radius: (mode3d === 'slice') ? 14 : (8 + norm * 10)
              });
            }
          }
        }
      }
    }
    needs3DStaticRedraw = true;
  }


  // Partikelfilter-Zustand (180 Partikel mit Position & Geschwindigkeit)
  const PF_COUNT = 180;

  let pfParticles = [];

  function initParticleFilter(cx, cy, cz) {
    pfParticles = [];
    for (let i = 0; i < PF_COUNT; i++) {
      pfParticles.push({
        x: Math.max(10, Math.min(MAP_W - 10, cx + (Math.random() - 0.5) * 140)),
        y: Math.max(10, Math.min(MAP_H - 10, cy + (Math.random() - 0.5) * 140)),
        z: cz || 100,
        vx: 0,
        vy: 0,
        w: 1.0 / PF_COUNT
      });
    }
  }

  // Prüft, ob ein Bewegungsschritt durch eine geschlossene Wand führt
    function isBlockedBySolidWall(x1, y1, x2, y2, pz) {
    const targetFloor = (pz !== undefined) ? getFloorFromZ(pz) : currentFloor;
    for (let i = 0; i < elements.length; i++) {
      const el = elements[i];
      if (el.type === 'zone' || el.type === 'furn' || el.type === 'door_open') continue;
      if (((el.floor !== undefined) ? el.floor : 0) !== targetFloor) continue;
      if (linesIntersect(x1, y1, x2, y2, el.x1, el.y1, el.x2, el.y2)) return true;
    }
    return false;
  }


  // Kürzester Abstand eines Punktes (px, py) zur Funkstrecke (ax, ay) -> (bx, by)
  function pointToSegmentDist(px, py, ax, ay, bx, by) {
    const dx = bx - ax, dy = by - ay;
    const lenSq = dx * dx + dy * dy;
    if (lenSq === 0) return Math.hypot(px - ax, py - ay);
    let t = ((px - ax) * dx + (py - ay) * dy) / lenSq;
    t = Math.max(0.08, Math.min(0.92, t));
    return Math.hypot(px - (ax + t * dx), py - (ay + t * dy));
  }

  function computeTriangulatedPoint() {
    if (isCalibrating) return null;
    const dropScale = precisionLevel === 1 ? 6.5 : (precisionLevel === 2 ? 4.0 : 2.5);
    const activeLinks = [];

    // 1. Alle aktuell gestörten Funkstrecken sammeln
    if (!mainRouterDisabled && hits1 >= requiredHits) {
      const eff1 = Math.max(0, drop1 - calibDrop1Offset);
      const f1 = 0.20 + Math.min(eff1 / dropScale, 1.0) * 0.70;
      activeLinks.push({
        ax: routerPos.x, ay: routerPos.y, az: routerPos.z || 100,
        bx: esp1Pos.x, by: esp1Pos.y, bz: esp1Pos.z || 80,
        tx: routerPos.x + (esp1Pos.x - routerPos.x) * f1,
        ty: routerPos.y + (esp1Pos.y - routerPos.y) * f1,
        tz: (routerPos.z || 100) + ((esp1Pos.z || 80) - (routerPos.z || 100)) * f1,
        strength: Math.max(0.2, smoothMot1 - threshold * 0.6) * 2.2
      });
    }

    for (let id = 2; id <= 9; id++) {
      if (disabledSats[id]) continue;
      const st = satStates[id];
      const sp = satPositions[id];
      const effDrop = Math.max(0, st.drop - (calibSatDropOffsets[id] || 0));

      if (st.paired && st.online && st.hits >= requiredHits) {
        const f = 0.20 + Math.min(effDrop / dropScale, 1.0) * 0.70;
        const targetPos = st.isEsp ? routerPos : esp1Pos;
        activeLinks.push({
          ax: targetPos.x, ay: targetPos.y, az: targetPos.z || 100,
          bx: sp.x, by: sp.y, bz: sp.z || 150,
          tx: targetPos.x + (sp.x - targetPos.x) * f,
          ty: targetPos.y + (sp.y - targetPos.y) * f,
          tz: (targetPos.z || 100) + ((sp.z || 150) - (targetPos.z || 100)) * f,
          strength: Math.max(0.2, st.smoothMot - threshold * 0.6) * (st.isEsp ? 1.8 : 1.1)
        });
      }

      if (st.paired && st.isEsp && st.online && st.dMot > threshold) {
        activeLinks.push({
          ax: sp.x, ay: sp.y, az: sp.z || 150,
          bx: esp1Pos.x, by: esp1Pos.y, bz: esp1Pos.z || 80,
          tx: (sp.x + esp1Pos.x) * 0.5,
          ty: (sp.y + esp1Pos.y) * 0.5,
          tz: ((sp.z || 150) + (esp1Pos.z || 80)) * 0.5,
          strength: Math.max(0.2, st.dMot - threshold * 0.6) * 2.0
        });
      }
    }

    if (activeLinks.length === 0) {
      pfParticles = [];
      return null;
    }

    // Schwerpunkt der aktuellen Störung als Startanker bestimmen
    let anchorX = 0, anchorY = 0, anchorZ = 0, totalStr = 0;
    for (let l = 0; l < activeLinks.length; l++) {
      anchorX += activeLinks[l].tx * activeLinks[l].strength;
      anchorY += activeLinks[l].ty * activeLinks[l].strength;
      anchorZ += activeLinks[l].tz * activeLinks[l].strength;
      totalStr += activeLinks[l].strength;
    }
    anchorX /= totalStr; anchorY /= totalStr; anchorZ /= totalStr;

    if (pfParticles.length === 0) {
      initParticleFilter(anchorX, anchorY, anchorZ);
    }

    // 2. Partikel bewegen (Motion-Modell mit Wand-Kollision) & gewichten
    const maxStepPx = cmToPx(35); // Max. ~35 cm Sprung pro Update-Zyklus
    const sigma = cmToPx(precisionLevel === 3 ? 55 : (precisionLevel === 2 ? 85 : 120));
    let weightSum = 0;

    for (let i = 0; i < PF_COUNT; i++) {
      const p = pfParticles[i];
      // 10% der Partikel streuen gezielt um den neuen Schwerpunkt, falls jemand schnell die Zone wechselt
      if (Math.random() < 0.10) {
        p.x = Math.max(10, Math.min(MAP_W - 10, anchorX + (Math.random() - 0.5) * sigma * 1.5));
        p.y = Math.max(10, Math.min(MAP_H - 10, anchorY + (Math.random() - 0.5) * sigma * 1.5));
        p.vx = 0; p.vy = 0;
      } else {
        const nx = p.x + p.vx * 0.6 + (Math.random() - 0.5) * maxStepPx;
        const ny = p.y + p.vy * 0.6 + (Math.random() - 0.5) * maxStepPx;
        const clampedX = Math.max(10, Math.min(MAP_W - 10, nx));
        const clampedY = Math.max(10, Math.min(MAP_H - 10, ny));

        // Wand-Check: Partikel prallen an geschlossenen Wänden ab!
        if (!isBlockedBySolidWall(p.x, p.y, clampedX, clampedY, p.z)) {
          p.vx = clampedX - p.x;
          p.vy = clampedY - p.y;
          p.x = clampedX;
          p.y = clampedY;
        } else {
          p.vx *= -0.3;
          p.vy *= -0.3;
        }
      }
      p.z += (anchorZ - p.z) * 0.25;

      // Wahrscheinlichkeit (Likelihood) anhand der Nähe zur Funklinie + Schwerpunkt berechnen
      let logLikelihood = 0;
      for (let l = 0; l < activeLinks.length; l++) {
        const lk = activeLinks[l];
        const rayDist = pointToSegmentDist(p.x, p.y, lk.ax, lk.ay, lk.bx, lk.by);
        const targetDist = Math.hypot(p.x - lk.tx, p.y - lk.ty);
        const combinedDist = (rayDist * 0.65) + (targetDist * 0.35);
        logLikelihood -= ((combinedDist * combinedDist) / (2 * sigma * sigma)) * lk.strength;
      }
      p.w = Math.exp(Math.max(-30, logLikelihood)) + 1e-6;
      weightSum += p.w;
    }

    // 3. Gewichteten Schwerpunkt (geschätzte Position) berechnen & Systematic Resampling
    let estX = 0, estY = 0, estZ = 0;
    for (let i = 0; i < PF_COUNT; i++) {
      pfParticles[i].w /= weightSum;
      estX += pfParticles[i].x * pfParticles[i].w;
      estY += pfParticles[i].y * pfParticles[i].w;
      estZ += pfParticles[i].z * pfParticles[i].w;
    }

    const resampled = [];
    let cumW = pfParticles[0].w;
    let idx = 0;
    const step = 1.0 / PF_COUNT;
    const startOffset = Math.random() * step;
    for (let i = 0; i < PF_COUNT; i++) {
      const target = startOffset + i * step;
      while (target > cumW && idx < PF_COUNT - 1) {
        idx++;
        cumW += pfParticles[idx].w;
      }
      const src = pfParticles[idx];
      resampled.push({ x: src.x, y: src.y, z: src.z, vx: src.vx, vy: src.vy, w: step });
    }
    pfParticles = resampled;

    const now = Date.now();
    if (motionTrail.length === 0 || now - motionTrail[motionTrail.length - 1].t > 120) {
      motionTrail.push({ x: estX, y: estY, z: estZ, t: now });
      if (motionTrail.length > 25) motionTrail.shift();
    }
      return { x: estX, y: estY, z: estZ };
  }

  function drawTrail() {
    const now = Date.now();

    motionTrail = motionTrail.filter(p => now - p.t < 4500);
    if (motionTrail.length < 2) return;
    ctx.save(); ctx.lineCap = 'round';
    for (let i = 1; i < motionTrail.length; i++) {
      const p0 = motionTrail[i - 1], p1 = motionTrail[i];
      const alpha = Math.max(0, 1 - (now - p1.t) / 4500) * 0.65;
      ctx.strokeStyle = 'rgba(255, 82, 82, ' + alpha + ')'; ctx.lineWidth = 4 + alpha * 6;
      ctx.beginPath(); ctx.moveTo(p0.x, p0.y); ctx.lineTo(p1.x, p1.y); ctx.stroke();
    }
    ctx.restore();
  }

  function drawTrail3D() {
    const now = Date.now();
    motionTrail = motionTrail.filter(p => now - p.t < 4500);
    if (motionTrail.length < 2) return;
    ctx.save(); ctx.lineCap = 'round';
    for (let i = 1; i < motionTrail.length; i++) {
      const p0 = project3D(motionTrail[i - 1].x, motionTrail[i - 1].y, motionTrail[i - 1].z);
      const p1 = project3D(motionTrail[i].x, motionTrail[i].y, motionTrail[i].z);
      const alpha = Math.max(0, 1 - (now - motionTrail[i].t) / 4500) * 0.65;
      ctx.strokeStyle = 'rgba(255, 82, 82, ' + alpha + ')'; ctx.lineWidth = 4 + alpha * 6;
      ctx.beginPath(); ctx.moveTo(p0.x, p0.y); ctx.lineTo(p1.x, p1.y); ctx.stroke();
    }
    ctx.restore();
  }
    
    function renderStatic3DScene(targetCtx) {
    targetCtx.clearRect(0, 0, canvas.width, canvas.height);
    targetCtx.save();
    targetCtx.fillStyle = '#0e1116';
    targetCtx.fillRect(0, 0, canvas.width, canvas.height);

    const c0 = project3D(0, 0, 0), c1 = project3D(MAP_W, 0, 0), c2 = project3D(MAP_W, MAP_H, 0), c3 = project3D(0, MAP_H, 0);
    targetCtx.fillStyle = '#161b22';
    targetCtx.beginPath(); targetCtx.moveTo(c0.x, c0.y); targetCtx.lineTo(c1.x, c1.y); targetCtx.lineTo(c2.x, c2.y); targetCtx.lineTo(c3.x, c3.y); targetCtx.closePath(); targetCtx.fill();
    targetCtx.strokeStyle = '#30363d'; targetCtx.lineWidth = 2; targetCtx.stroke();

    targetCtx.strokeStyle = 'rgba(255,255,255,0.06)'; targetCtx.lineWidth = 1;
    for (let x = 0; x <= MAP_W; x += GRID_SIZE * 2) {
      const pA = project3D(x, 0, 0), pB = project3D(x, MAP_H, 0);
      targetCtx.beginPath(); targetCtx.moveTo(pA.x, pA.y); targetCtx.lineTo(pB.x, pB.y); targetCtx.stroke();
    }
    for (let y = 0; y <= MAP_H; y += GRID_SIZE * 2) {
      const pA = project3D(0, y, 0), pB = project3D(MAP_W, y, 0);
      targetCtx.beginPath(); targetCtx.moveTo(pA.x, pA.y); targetCtx.lineTo(pB.x, pB.y); targetCtx.stroke();
    }

    drawHeatmap3DTo(targetCtx);

    const roomH = parseInt(document.getElementById('zRoom').value) || 250;
    const usedFloors = new Set([0]);
    for (let i = 0; i < elements.length; i++) usedFloors.add((elements[i].floor !== undefined) ? elements[i].floor : 0);
    usedFloors.add(getFloorFromZ(routerPos.z || 100));
    usedFloors.add(getFloorFromZ(esp1Pos.z || 80));
    for (let id = 2; id <= 9; id++) {
      if (satStates[id] && satStates[id].paired) usedFloors.add(getFloorFromZ(satPositions[id].z || 150));
    }
    usedFloors.forEach(fl => {

      if (fl === 0) return;
      const zFl = fl * roomH;
      const f0 = project3D(0, 0, zFl), f1 = project3D(MAP_W, 0, zFl), f2 = project3D(MAP_W, MAP_H, zFl), f3 = project3D(0, MAP_H, zFl);
      targetCtx.fillStyle = 'rgba(79, 195, 247, 0.04)';
      targetCtx.strokeStyle = 'rgba(79, 195, 247, 0.25)';
      targetCtx.lineWidth = 1;
      targetCtx.beginPath(); targetCtx.moveTo(f0.x, f0.y); targetCtx.lineTo(f1.x, f1.y); targetCtx.lineTo(f2.x, f2.y); targetCtx.lineTo(f3.x, f3.y); targetCtx.closePath();
      targetCtx.fill(); targetCtx.stroke();
    });

    const cx3D = MAP_W / 2, cy3D = MAP_H / 2;
    const cosZ3D = Math.cos(rotZ3D), sinZ3D = Math.sin(rotZ3D);
    function getDepth3D(el) {
      const mx = (el.x1 + el.x2) * 0.5 - cx3D;
      const my = (el.y1 + el.y2) * 0.5 - cy3D;
      const fl = (el.floor !== undefined) ? el.floor : 0;
      return (mx * sinZ3D + my * cosZ3D) + fl * 500;
    }
    const sortedEls = elements.slice().sort((a, b) => {
      if (a.type === 'zone' && b.type !== 'zone') return -1;
      if (b.type === 'zone' && a.type !== 'zone') return 1;
      return getDepth3D(a) - getDepth3D(b);
    });

    for (let i = 0; i < sortedEls.length; i++) {
      const el = sortedEls[i];
      const zOff = ((el.floor !== undefined) ? el.floor : 0) * roomH;

      if (el.type === 'zone') {
        const minX = Math.min(el.x1, el.x2), maxX = Math.max(el.x1, el.x2);
        const minY = Math.min(el.y1, el.y2), maxY = Math.max(el.y1, el.y2);
        const zb = [project3D(minX, minY, 2 + zOff), project3D(maxX, minY, 2 + zOff), project3D(maxX, maxY, 2 + zOff), project3D(minX, maxY, 2 + zOff)];
        targetCtx.save();
        targetCtx.fillStyle = 'rgba(171, 71, 188, 0.14)';
        targetCtx.strokeStyle = 'rgba(206, 147, 216, 0.75)';
        targetCtx.lineWidth = 1.5;
        targetCtx.setLineDash([5, 4]);
        targetCtx.beginPath();
        targetCtx.moveTo(zb[0].x, zb[0].y); targetCtx.lineTo(zb[1].x, zb[1].y);
        targetCtx.lineTo(zb[2].x, zb[2].y); targetCtx.lineTo(zb[3].x, zb[3].y);
        targetCtx.closePath(); targetCtx.fill(); targetCtx.stroke();
        targetCtx.setLineDash([]);
        const zCenter = project3D((minX + maxX) / 2, (minY + maxY) / 2, 4 + zOff);
        targetCtx.fillStyle = '#e1bee7'; targetCtx.font = 'bold 11px sans-serif'; targetCtx.textAlign = 'center';
        targetCtx.fillText(el.label || 'Zone', zCenter.x, zCenter.y);
        targetCtx.restore();
        continue;
      }

      if (el.type === 'furn') {
        const minX = Math.min(el.x1, el.x2), maxX = Math.max(el.x1, el.x2);
        const minY = Math.min(el.y1, el.y2), maxY = Math.max(el.y1, el.y2);
        const wPx = maxX - minX, dPx = maxY - minY;
        const hCm = el.h || 75;
        const rot = el.rot || 0;
        const kind = el.preset || '';

        const extraRad3D = (((el.angleDeg || 0) % 90) * Math.PI) / 180;
        const furnCx = (minX + maxX) / 2, furnCy = (minY + maxY) / 2;
        function rotPt3D(px, py) {
          if (extraRad3D === 0) return { x: px, y: py };
          const dx = px - furnCx, dy = py - furnCy;
          return {
            x: furnCx + dx * Math.cos(extraRad3D) - dy * Math.sin(extraRad3D),
            y: furnCy + dx * Math.sin(extraRad3D) + dy * Math.cos(extraRad3D)
          };
        }

        function drawSubBox3D(xA, yA, xB, yB, z0, z1, sideCol, topCol, strokeCol) {
          const p0 = rotPt3D(xA, yA), p1 = rotPt3D(xB, yA), p2 = rotPt3D(xB, yB), p3 = rotPt3D(xA, yB);
          const b = [project3D(p0.x, p0.y, z0 + zOff), project3D(p1.x, p1.y, z0 + zOff), project3D(p2.x, p2.y, z0 + zOff), project3D(p3.x, p3.y, z0 + zOff)];
          const t = [project3D(p0.x, p0.y, z1 + zOff), project3D(p1.x, p1.y, z1 + zOff), project3D(p2.x, p2.y, z1 + zOff), project3D(p3.x, p3.y, z1 + zOff)];
          targetCtx.lineWidth = 1.1; targetCtx.strokeStyle = strokeCol; targetCtx.fillStyle = sideCol;
          for (let s = 0; s < 4; s++) {
            const n = (s + 1) % 4;
            targetCtx.beginPath(); targetCtx.moveTo(b[s].x, b[s].y); targetCtx.lineTo(b[n].x, b[n].y);
            targetCtx.lineTo(t[n].x, t[n].y); targetCtx.lineTo(t[s].x, t[s].y); targetCtx.closePath();
            targetCtx.fill(); targetCtx.stroke();
          }
          targetCtx.fillStyle = topCol;
          targetCtx.beginPath(); targetCtx.moveTo(t[0].x, t[0].y); targetCtx.lineTo(t[1].x, t[1].y);
          targetCtx.lineTo(t[2].x, t[2].y); targetCtx.lineTo(t[3].x, t[3].y); targetCtx.closePath();
          targetCtx.fill(); targetCtx.stroke();
        }

        if (kind === 'desk' || kind === 'dining' || kind === 'coffeetable') {
          const legW = Math.min(wPx, dPx) * 0.1;
          const topThick = Math.min(6, hCm * 0.12);
          const legTop = hCm - topThick;
          drawSubBox3D(minX, minY, minX + legW, minY + legW, 0, legTop, 'rgba(78,52,46,0.85)', 'rgba(93,64,55,0.9)', '#a1887f');
          drawSubBox3D(maxX - legW, minY, maxX, minY + legW, 0, legTop, 'rgba(78,52,46,0.85)', 'rgba(93,64,55,0.9)', '#a1887f');
          drawSubBox3D(maxX - legW, maxY - legW, maxX, maxY, 0, legTop, 'rgba(78,52,46,0.85)', 'rgba(93,64,55,0.9)', '#a1887f');
          drawSubBox3D(minX, maxY - legW, minX + legW, maxY, 0, legTop, 'rgba(78,52,46,0.85)', 'rgba(93,64,55,0.9)', '#a1887f');
          drawSubBox3D(minX, minY, maxX, maxY, legTop, hCm, 'rgba(121,85,72,0.8)', 'rgba(161,136,127,0.9)', '#d7ccc8');
        } else if (kind === 'couch' || kind === 'couch_l') {
          const backH = hCm + 38, armH = hCm + 18;
          const backThick = Math.min(wPx, dPx) * 0.24, armThick = Math.min(wPx, dPx) * 0.15;
          drawSubBox3D(minX, minY, maxX, maxY, 0, hCm, 'rgba(55,71,79,0.75)', 'rgba(84,110,122,0.88)', '#b0bec5');
          if (rot === 0) drawSubBox3D(minX, minY, maxX, minY + backThick, hCm, backH, 'rgba(69,90,100,0.85)', 'rgba(120,144,156,0.92)', '#cfd8dc');
          else if (rot === 1) drawSubBox3D(maxX - backThick, minY, maxX, maxY, hCm, backH, 'rgba(69,90,100,0.85)', 'rgba(120,144,156,0.92)', '#cfd8dc');
          else if (rot === 2) drawSubBox3D(minX, maxY - backThick, maxX, maxY, hCm, backH, 'rgba(69,90,100,0.85)', 'rgba(120,144,156,0.92)', '#cfd8dc');
          else drawSubBox3D(minX, minY, minX + backThick, maxY, hCm, backH, 'rgba(69,90,100,0.85)', 'rgba(120,144,156,0.92)', '#cfd8dc');
          if (wPx >= dPx) {
            drawSubBox3D(minX, minY, minX + armThick, maxY, hCm, armH, 'rgba(69,90,100,0.8)', 'rgba(100,125,138,0.9)', '#b0bec5');
            drawSubBox3D(maxX - armThick, minY, maxX, maxY, hCm, armH, 'rgba(69,90,100,0.8)', 'rgba(100,125,138,0.9)', '#b0bec5');
          } else {
            drawSubBox3D(minX, minY, maxX, minY + armThick, hCm, armH, 'rgba(69,90,100,0.8)', 'rgba(100,125,138,0.9)', '#b0bec5');
            drawSubBox3D(minX, maxY - armThick, maxX, maxY, hCm, armH, 'rgba(69,90,100,0.8)', 'rgba(100,125,138,0.9)', '#b0bec5');
          }
        } else if (kind === 'bed') {
          const headH = hCm + 45, headThick = Math.min(wPx, dPx) * 0.1;
          drawSubBox3D(minX, minY, maxX, maxY, 0, hCm, 'rgba(69,90,100,0.75)', 'rgba(207,216,220,0.88)', '#eceff1');
          if (rot === 0) {
            drawSubBox3D(minX, minY, maxX, minY + headThick, 0, headH, 'rgba(93,64,55,0.88)', 'rgba(121,85,72,0.95)', '#d7ccc8');
            const pW = wPx * 0.35, pD = dPx * 0.18;
            drawSubBox3D(minX + wPx * 0.1, minY + headThick + 4, minX + wPx * 0.1 + pW, minY + headThick + 4 + pD, hCm, hCm + 10, 'rgba(255,255,255,0.85)', '#ffffff', '#b0bec5');
            drawSubBox3D(maxX - wPx * 0.1 - pW, minY + headThick + 4, maxX - wPx * 0.1, minY + headThick + 4 + pD, hCm, hCm + 10, 'rgba(255,255,255,0.85)', '#ffffff', '#b0bec5');
          } else if (rot === 1) {
            drawSubBox3D(maxX - headThick, minY, maxX, maxY, 0, headH, 'rgba(93,64,55,0.88)', 'rgba(121,85,72,0.95)', '#d7ccc8');
            const pW = wPx * 0.18, pD = dPx * 0.35;
            drawSubBox3D(maxX - headThick - 4 - pW, minY + dPx * 0.1, maxX - headThick - 4, minY + dPx * 0.1 + pD, hCm, hCm + 10, 'rgba(255,255,255,0.85)', '#ffffff', '#b0bec5');
            drawSubBox3D(maxX - headThick - 4 - pW, maxY - dPx * 0.1 - pD, maxX - headThick - 4, maxY - dPx * 0.1, hCm, hCm + 10, 'rgba(255,255,255,0.85)', '#ffffff', '#b0bec5');
          } else if (rot === 2) {
            drawSubBox3D(minX, maxY - headThick, maxX, maxY, 0, headH, 'rgba(93,64,55,0.88)', 'rgba(121,85,72,0.95)', '#d7ccc8');
            const pW = wPx * 0.35, pD = dPx * 0.18;
            drawSubBox3D(minX + wPx * 0.1, maxY - headThick - 4 - pD, minX + wPx * 0.1 + pW, maxY - headThick - 4, hCm, hCm + 10, 'rgba(255,255,255,0.85)', '#ffffff', '#b0bec5');
            drawSubBox3D(maxX - wPx * 0.1 - pW, maxY - headThick - 4 - pD, maxX - wPx * 0.1, maxY - headThick - 4, hCm, hCm + 10, 'rgba(255,255,255,0.85)', '#ffffff', '#b0bec5');
          } else {
            drawSubBox3D(minX, minY, minX + headThick, maxY, 0, headH, 'rgba(93,64,55,0.88)', 'rgba(121,85,72,0.95)', '#d7ccc8');
            const pW = wPx * 0.18, pD = dPx * 0.35;
            drawSubBox3D(minX + headThick + 4, minY + dPx * 0.1, minX + headThick + 4 + pW, minY + dPx * 0.1 + pD, hCm, hCm + 10, 'rgba(255,255,255,0.85)', '#ffffff', '#b0bec5');
            drawSubBox3D(minX + headThick + 4, maxY - dPx * 0.1 - pD, minX + headThick + 4 + pW, maxY - dPx * 0.1, hCm, hCm + 10, 'rgba(255,255,255,0.85)', '#ffffff', '#b0bec5');
          }
        } else if (kind === 'wardrobe' || kind === 'shelf') {
          drawSubBox3D(minX, minY, maxX, maxY, 0, hCm, 'rgba(93,64,55,0.72)', 'rgba(141,110,99,0.88)', '#d7ccc8');
          const midX = (minX + maxX) / 2;
          targetCtx.strokeStyle = '#ffe0b2'; targetCtx.lineWidth = 1.4;
          if (kind === 'wardrobe') {
            const pb = rotPt3D(midX, maxY), pt = rotPt3D(midX, maxY);
            const pBot = project3D(pb.x, pb.y, 5 + zOff), pTop = project3D(pt.x, pt.y, hCm - 5 + zOff);
            targetCtx.beginPath(); targetCtx.moveTo(pBot.x, pBot.y); targetCtx.lineTo(pTop.x, pTop.y); targetCtx.stroke();
          } else {
            for (let zS = 40; zS < hCm; zS += 40) {
              const pa = rotPt3D(minX, maxY), pb = rotPt3D(maxX, maxY);
              const s1 = project3D(pa.x, pa.y, zS + zOff), s2 = project3D(pb.x, pb.y, zS + zOff);
              targetCtx.beginPath(); targetCtx.moveTo(s1.x, s1.y); targetCtx.lineTo(s2.x, s2.y); targetCtx.stroke();
            }
          }
        } else {
          drawSubBox3D(minX, minY, maxX, maxY, 0, hCm, 'rgba(109, 76, 65, 0.55)', 'rgba(141, 110, 99, 0.78)', '#bcaaa4');
        }
        continue;
      }

      function drawWallSegment3D(zLow, zHigh, fillCol, strokeCol) {
        if (zHigh <= zLow) return;
        const b1 = project3D(el.x1, el.y1, zLow + zOff), b2 = project3D(el.x2, el.y2, zLow + zOff);
        const t1 = project3D(el.x1, el.y1, zHigh + zOff), t2 = project3D(el.x2, el.y2, zHigh + zOff);
        targetCtx.beginPath(); targetCtx.moveTo(b1.x, b1.y); targetCtx.lineTo(b2.x, b2.y); targetCtx.lineTo(t2.x, t2.y); targetCtx.lineTo(t1.x, t1.y); targetCtx.closePath();
        targetCtx.fillStyle = fillCol; targetCtx.strokeStyle = strokeCol; targetCtx.lineWidth = 1.5; targetCtx.fill(); targetCtx.stroke();
      }

      const wAlpha = (parseInt(document.getElementById('wallAlphaSlider') ? document.getElementById('wallAlphaSlider').value : 35) || 35) / 100.0;
      const glassAlpha = Math.min(0.85, wAlpha * 0.85);

      if (el.type === 'window') {
        const sillH = Math.min(90, roomH * 0.35), winTop = Math.min(210, roomH * 0.88);
        drawWallSegment3D(0, sillH, 'rgba(207, 216, 220, ' + wAlpha.toFixed(2) + ')', '#cfd8dc');
        drawWallSegment3D(sillH, winTop, 'rgba(41, 182, 246, ' + glassAlpha.toFixed(2) + ')', '#29b6f6');
        drawWallSegment3D(winTop, roomH, 'rgba(207, 216, 220, ' + wAlpha.toFixed(2) + ')', '#cfd8dc');
      } else if (el.type === 'balcony') {
        const balcTop = Math.min(215, roomH * 0.9);
        drawWallSegment3D(0, balcTop, 'rgba(0, 229, 255, ' + glassAlpha.toFixed(2) + ')', '#00e5ff');
        drawWallSegment3D(balcTop, roomH, 'rgba(207, 216, 220, ' + wAlpha.toFixed(2) + ')', '#cfd8dc');
      } else if (el.type === 'door') {
        const doorTop = Math.min(205, roomH * 0.85);
        drawWallSegment3D(0, doorTop, 'rgba(255, 179, 0, ' + wAlpha.toFixed(2) + ')', '#ffb300');
        drawWallSegment3D(doorTop, roomH, 'rgba(207, 216, 220, ' + wAlpha.toFixed(2) + ')', '#cfd8dc');
      } else if (el.type === 'door_open') {
        const doorTop = Math.min(205, roomH * 0.85);
        drawWallSegment3D(doorTop, roomH, 'rgba(207, 216, 220, ' + wAlpha.toFixed(2) + ')', '#cfd8dc');
        const angle = Math.atan2(el.y2 - el.y1, el.x2 - el.x1) - Math.PI / 4;
        const len = Math.hypot(el.x2 - el.x1, el.y2 - el.y1) * 0.85;
        const ox = el.x1 + Math.cos(angle) * len, oy = el.y1 + Math.sin(angle) * len;
        const ob1 = project3D(el.x1, el.y1, zOff), ob2 = project3D(ox, oy, zOff);
        const ot1 = project3D(el.x1, el.y1, doorTop + zOff), ot2 = project3D(ox, oy, doorTop + zOff);
        targetCtx.beginPath(); targetCtx.moveTo(ob1.x, ob1.y); targetCtx.lineTo(ob2.x, ob2.y); targetCtx.lineTo(ot2.x, ot2.y); targetCtx.lineTo(ot1.x, ot1.y); targetCtx.closePath();
        targetCtx.fillStyle = 'rgba(255, 179, 0, ' + wAlpha.toFixed(2) + ')'; targetCtx.strokeStyle = '#ffb300'; targetCtx.lineWidth = 1.5; targetCtx.fill(); targetCtx.stroke();
      } else if (el.type === 'thick') {
        drawWallSegment3D(0, roomH, 'rgba(230, 235, 240, ' + Math.min(1.0, wAlpha * 1.25).toFixed(2) + ')', '#ffffff');
      } else {
        drawWallSegment3D(0, roomH, 'rgba(207, 216, 220, ' + wAlpha.toFixed(2) + ')', '#cfd8dc');
      }
    }

        function drawNode3D(pos, color, label) {
      const zVal = (pos.z !== undefined) ? pos.z : 100;
      const nodeFloor = getFloorFromZ(zVal);
      const floorBaseZ = nodeFloor * roomH;
      const flTag = (nodeFloor !== 0) ? (' [' + (FLOOR_NAMES[String(nodeFloor)] || ('E' + nodeFloor)) + ']') : '';

      const floorPt = project3D(pos.x, pos.y, floorBaseZ);
      const airPt = project3D(pos.x, pos.y, zVal);
      targetCtx.strokeStyle = 'rgba(255,255,255,0.35)'; targetCtx.setLineDash([3, 3]);
      targetCtx.beginPath(); targetCtx.moveTo(floorPt.x, floorPt.y); targetCtx.lineTo(airPt.x, airPt.y); targetCtx.stroke(); targetCtx.setLineDash([]);
      targetCtx.fillStyle = 'rgba(0,0,0,0.5)'; targetCtx.beginPath(); targetCtx.arc(floorPt.x, floorPt.y, 5, 0, Math.PI * 2); targetCtx.fill();
      targetCtx.fillStyle = color; targetCtx.beginPath(); targetCtx.arc(airPt.x, airPt.y, 9, 0, Math.PI * 2); targetCtx.fill();
      targetCtx.strokeStyle = '#fff'; targetCtx.lineWidth = 2; targetCtx.stroke();
      targetCtx.fillStyle = '#fff'; targetCtx.font = 'bold 11px sans-serif'; targetCtx.textAlign = 'center';
      targetCtx.fillText(label + flTag + ' (' + zVal + 'cm)', airPt.x, airPt.y - 13);
      return airPt;
    }


    const rAir = drawNode3D(routerPos, mainRouterDisabled ? '#555' : '#2979ff', mainRouterName + (mainRouterDisabled ? ' [AUS]' : ''));
    const e1Air = drawNode3D(esp1Pos, '#ff9100', 'Haupt-ESP');
    if (!mainRouterDisabled) {
      targetCtx.strokeStyle = 'rgba(255,255,255,0.25)'; targetCtx.lineWidth = 1;
      targetCtx.beginPath(); targetCtx.moveTo(rAir.x, rAir.y); targetCtx.lineTo(e1Air.x, e1Air.y); targetCtx.stroke();
    }
    for (let id = 2; id <= 9; id++) {
      const st = satStates[id];
      if (!st.paired) continue;
      const isMuted = !!disabledSats[id];
      const sp = satPositions[id];
      const sLabel = (st.isEsp ? ('E' + (id - 1)) : ('R' + (id - 1))) + (isMuted ? ' [AUS]' : '');
      const sAir = drawNode3D(sp, (isMuted || !st.online) ? '#555' : (st.isEsp ? '#00e5ff' : '#00e676'), sLabel);
      if (!isMuted) {
        const targetAir = st.isEsp ? rAir : e1Air;
        targetCtx.strokeStyle = 'rgba(0, 229, 255, 0.25)'; targetCtx.lineWidth = 1;
        targetCtx.beginPath(); targetCtx.moveTo(targetAir.x, targetAir.y); targetCtx.lineTo(sAir.x, sAir.y); targetCtx.stroke();
      }
    }
    targetCtx.restore();
  }

  function drawHeatmap3DTo(c) {
    const mode3d = document.getElementById('hm3dMode') ? document.getElementById('hm3dMode').value : 'rays';
    if (mode3d === 'off') return;
    c.save();
    if (mode3d === 'rays') {
      c.globalCompositeOperation = 'lighter';
      c.lineCap = 'round';
      const batchKeys = Object.keys(heatmap3DRayBatches);
      for (let k = 0; k < batchKeys.length; k++) {
        const batch = heatmap3DRayBatches[batchKeys[k]];
        const segs = batch.segs;
        c.beginPath();
        for (let i = 0; i < segs.length; i++) {
          const s = segs[i];
          const p1 = project3D(s.x1, s.y1, s.z1);
          const p2 = project3D(s.x2, s.y2, s.z2);
          c.moveTo(p1.x, p1.y);
          c.lineTo(p2.x, p2.y);
        }
        c.lineWidth = 14 * zoom3D;
        c.strokeStyle = batch.haloCol;
        c.stroke();
        c.lineWidth = 4.5 * zoom3D;
        c.strokeStyle = batch.coreCol;
        c.stroke();
      }
      c.globalCompositeOperation = 'source-over';
    } else {
      for (let i = 0; i < heatmap3DPoints.length; i++) {
        const pt = heatmap3DPoints[i];
        const p = project3D(pt.x, pt.y, pt.z);
        c.fillStyle = pt.color;
        c.beginPath();
        c.arc(p.x, p.y, pt.radius * zoom3D, 0, Math.PI * 2);
        c.fill();
      }
    }
    c.restore();
  }

  function drawRoom3D() {
    if (needsWifiRecalc || needs3DStaticRedraw) {
      if (needsWifiRecalc) {
        recalcWifiHeatmap();
        recalcHeatmap3D();
      }
      renderStatic3DScene(bg3dCtx);
      needs3DStaticRedraw = false;
    }

    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.drawImage(bg3dCanvas, 0, 0);

    ctx.save();
    const rAir = project3D(routerPos.x, routerPos.y, routerPos.z || 100);
    const e1Air = project3D(esp1Pos.x, esp1Pos.y, esp1Pos.z || 80);
    if (!mainRouterDisabled && hits1 >= requiredHits) {
      ctx.strokeStyle = 'rgba(255, 23, 68, 0.9)'; ctx.lineWidth = 3;
      ctx.beginPath(); ctx.moveTo(rAir.x, rAir.y); ctx.lineTo(e1Air.x, e1Air.y); ctx.stroke();
    }
    for (let id = 2; id <= 9; id++) {
      const st = satStates[id];
      if (!st.paired || disabledSats[id] || !st.online || st.hits < requiredHits) continue;
      const sAir = project3D(satPositions[id].x, satPositions[id].y, satPositions[id].z || 150);
      const targetAir = st.isEsp ? rAir : e1Air;
      ctx.strokeStyle = 'rgba(255, 23, 68, 0.9)'; ctx.lineWidth = 3;
      ctx.beginPath(); ctx.moveTo(targetAir.x, targetAir.y); ctx.lineTo(sAir.x, sAir.y); ctx.stroke();
    }

    drawTrail3D();
    const tri = computeTriangulatedPoint();
    const lerpFactor = 1.0 - (smoothing * 0.9);
          if (tri) {
      spotAlpha = Math.min(1, spotAlpha + 0.18);
      spotPos.x += (tri.x - spotPos.x) * lerpFactor;
      spotPos.y += (tri.y - spotPos.y) * lerpFactor;
      spotPos.z += (tri.z - spotPos.z) * lerpFactor;
      const activeFloor = getFloorFromZ(spotPos.z);
      const activeZone = detectZoneAt(spotPos.x, spotPos.y, spotPos.z);
      lastTriggeredZone = (FLOOR_NAMES[String(activeFloor)] || ('E' + activeFloor)) + ': ' + activeZone;
      document.getElementById('floorVal').innerText = FLOOR_NAMES[String(activeFloor)] || ('Etage ' + activeFloor);
      document.getElementById('zoneVal').innerText = activeZone;




      document.getElementById('triPosVal').innerText = pxToCm(spotPos.x) + ' / ' + pxToCm(spotPos.y) + ' / H:' + Math.round(spotPos.z) + ' cm';
      playBeep(smoothMot1);
    } else {
      spotAlpha = Math.max(0, spotAlpha - 0.05);
      if (spotAlpha <= 0.01) {
        document.getElementById('triPosVal').innerText = '--';
        document.getElementById('zoneVal').innerText = '--';
      }
    }
    if (spotAlpha > 0.01) {
      const floorSpot = project3D(spotPos.x, spotPos.y, 0);
      const airSpot = project3D(spotPos.x, spotPos.y, spotPos.z);
      ctx.strokeStyle = 'rgba(255, 23, 68, ' + (0.6 * spotAlpha) + ')'; ctx.setLineDash([4, 4]);
      ctx.beginPath(); ctx.moveTo(floorSpot.x, floorSpot.y); ctx.lineTo(airSpot.x, airSpot.y); ctx.stroke(); ctx.setLineDash([]);
      ctx.fillStyle = 'rgba(255, 23, 68, ' + (0.25 * spotAlpha) + ')';
      ctx.beginPath(); ctx.ellipse(floorSpot.x, floorSpot.y, 18, 10, 0, 0, Math.PI * 2); ctx.fill();
      const r3d = 22 + Math.sin(pulsePhase) * 4;
      const grad = ctx.createRadialGradient(airSpot.x - 4, airSpot.y - 4, 2, airSpot.x, airSpot.y, r3d);
      grad.addColorStop(0, 'rgba(255, 138, 128, ' + spotAlpha + ')');
      grad.addColorStop(0.5, 'rgba(255, 23, 68, ' + (0.9 * spotAlpha) + ')');
      grad.addColorStop(1, 'rgba(255, 23, 68, 0)');
      ctx.fillStyle = grad; ctx.beginPath(); ctx.arc(airSpot.x, airSpot.y, r3d, 0, Math.PI * 2); ctx.fill();
      ctx.fillStyle = '#fff'; ctx.font = 'bold 12px sans-serif'; ctx.textAlign = 'center';
      ctx.fillText('BEWEGUNG (Z: ' + Math.round(spotPos.z) + ' cm)', airSpot.x, airSpot.y - r3d - 4);
    }
    ctx.restore();
  }
  function drawRoom() {
    if (is3DMode) { drawRoom3D(); return; }

    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.save(); ctx.fillStyle = '#121212'; ctx.fillRect(0, 0, canvas.width, canvas.height);
    ctx.fillStyle = '#888'; ctx.font = '10px sans-serif'; ctx.textAlign = 'center';
    for (let x = 0; x <= MAP_W; x += GRID_SIZE * 2) ctx.fillText((pxToCm(x) / 100).toFixed(1) + 'm', MARGIN_L + x, MARGIN_T - 8);
    ctx.textAlign = 'right';
    for (let y = 0; y <= MAP_H; y += GRID_SIZE * 2) ctx.fillText((pxToCm(y) / 100).toFixed(1) + 'm', MARGIN_L - 6, MARGIN_T + y + 3);
    ctx.restore();

    ctx.save(); ctx.translate(MARGIN_L, MARGIN_T);
    ctx.beginPath(); ctx.rect(0, 0, MAP_W, MAP_H); ctx.clip();
    ctx.fillStyle = '#181818'; ctx.fillRect(0, 0, MAP_W, MAP_H);

    if (bgImage) { ctx.globalAlpha = 0.35; ctx.drawImage(bgImage, 0, 0, MAP_W, MAP_H); ctx.globalAlpha = 1.0; }
    if (needsWifiRecalc) recalcWifiHeatmap();
    ctx.drawImage(wifiCanvas, 0, 0);

    ctx.strokeStyle = 'rgba(255,255,255,0.06)'; ctx.lineWidth = 1;
    for (let x = 0; x <= MAP_W; x += GRID_SIZE) { ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, MAP_H); ctx.stroke(); }
    for (let y = 0; y <= MAP_H; y += GRID_SIZE) { ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(MAP_W, y); ctx.stroke(); }

    // 1. Zuerst Raumzonen als Hintergrund-Flächen zeichnen
    for (let i = 0; i < elements.length; i++) {
      const el = elements[i];
      if (((el.floor !== undefined) ? el.floor : 0) !== currentFloor) continue;
      if (el.type === 'zone') {
        const minX = Math.min(el.x1, el.x2), maxX = Math.max(el.x1, el.x2);
        const minY = Math.min(el.y1, el.y2), maxY = Math.max(el.y1, el.y2);
        const w = maxX - minX, h = maxY - minY;
        const isSel = (i === selectedFurnIdx);
        ctx.save();
        ctx.fillStyle = 'rgba(171, 71, 188, 0.16)';
        ctx.fillRect(minX, minY, w, h);
        ctx.strokeStyle = isSel ? '#00e5ff' : '#ce93d8';
        ctx.lineWidth = isSel ? 2.5 : 1.5;
        ctx.setLineDash([6, 4]);
        ctx.strokeRect(minX, minY, w, h);
        ctx.setLineDash([]);
        ctx.fillStyle = '#e1bee7';
        ctx.font = 'bold 11px sans-serif';
        ctx.textAlign = 'left';
        ctx.fillText('ZONE: ' + (el.label || 'Raum'), minX + 6, minY + 15);
        ctx.restore();
      }
    }

    // 2. Möbel & Wände inkl. CAD-Maßzahlen zeichnen
    for (let i = 0; i < elements.length; i++) {
      const el = elements[i];
      if (((el.floor !== undefined) ? el.floor : 0) !== currentFloor) continue;
      if (el.type === 'zone') continue;

      if (el.type === 'zone') continue;
      if (el.type === 'furn') {
        const minX = Math.min(el.x1, el.x2), maxX = Math.max(el.x1, el.x2);
        const minY = Math.min(el.y1, el.y2), maxY = Math.max(el.y1, el.y2);
        const w = maxX - minX, h = maxY - minY;
        const rot = el.rot || 0;
        const kind = el.preset || '';
        const isSel = (i === selectedFurnIdx);

        ctx.save();
        const extraRad = (((el.angleDeg || 0) % 90) * Math.PI) / 180;
        if (extraRad !== 0) {
          ctx.translate(minX + w / 2, minY + h / 2);
          ctx.rotate(extraRad);
          ctx.translate(-(minX + w / 2), -(minY + h / 2));
        }

        if (kind === 'couch' || kind === 'couch_l') {
          ctx.fillStyle = 'rgba(84, 110, 122, 0.72)';
          ctx.fillRect(minX, minY, w, h);
          ctx.fillStyle = 'rgba(176, 190, 197, 0.85)';
          const backT = Math.min(w, h) * 0.22;
          if (rot === 0) ctx.fillRect(minX, minY, w, backT);
          else if (rot === 1) ctx.fillRect(maxX - backT, minY, backT, h);
          else if (rot === 2) ctx.fillRect(minX, maxY - backT, w, backT);
          else ctx.fillRect(minX, minY, backT, h);
        } else if (kind === 'bed') {
          ctx.fillStyle = 'rgba(144, 164, 174, 0.65)';
          ctx.fillRect(minX, minY, w, h);
          ctx.fillStyle = 'rgba(236, 239, 241, 0.9)';
          const headT = Math.min(w, h) * 0.14;
          if (rot === 0) {
            ctx.fillRect(minX, minY, w, headT);
            ctx.fillStyle = 'rgba(255,255,255,0.85)';
            ctx.fillRect(minX + w * 0.12, minY + headT + 4, w * 0.32, h * 0.18);
            ctx.fillRect(maxX - w * 0.44, minY + headT + 4, w * 0.32, h * 0.18);
          } else if (rot === 1) {
            ctx.fillRect(maxX - headT, minY, headT, h);
            ctx.fillStyle = 'rgba(255,255,255,0.85)';
            ctx.fillRect(maxX - headT - 4 - w * 0.18, minY + h * 0.12, w * 0.18, h * 0.32);
            ctx.fillRect(maxX - headT - 4 - w * 0.18, maxY - h * 0.44, w * 0.18, h * 0.32);
          } else if (rot === 2) {
            ctx.fillRect(minX, maxY - headT, w, headT);
            ctx.fillStyle = 'rgba(255,255,255,0.85)';
            ctx.fillRect(minX + w * 0.12, maxY - headT - 4 - h * 0.18, w * 0.32, h * 0.18);
            ctx.fillRect(maxX - w * 0.44, maxY - headT - 4 - h * 0.18, w * 0.32, h * 0.18);
          } else {
            ctx.fillRect(minX, minY, headT, h);
            ctx.fillStyle = 'rgba(255,255,255,0.85)';
            ctx.fillRect(minX + headT + 4, minY + h * 0.12, w * 0.18, h * 0.32);
            ctx.fillRect(minX + headT + 4, maxY - h * 0.44, w * 0.18, h * 0.32);
          }
        } else {
          ctx.fillStyle = 'rgba(141, 110, 99, 0.58)';
          ctx.fillRect(minX, minY, w, h);
        }

        ctx.strokeStyle = isSel ? '#00e5ff' : '#bcaaa4';
        ctx.lineWidth = isSel ? 2.5 : 1.5;
        ctx.strokeRect(minX, minY, w, h);

        ctx.fillStyle = '#fff'; ctx.font = 'bold 10px sans-serif'; ctx.textAlign = 'center';
        const txt = (el.label || 'Moebel') + ' (' + (el.h || 75) + 'cm)';
        ctx.fillText(txt, minX + w / 2, minY + h / 2 + 4);
        ctx.restore();
        continue;
      }

      ctx.beginPath(); ctx.moveTo(el.x1, el.y1); ctx.lineTo(el.x2, el.y2);
      if (el.type === 'thick') { ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 6; }
      else if (el.type === 'window') { ctx.strokeStyle = '#29b6f6'; ctx.lineWidth = 4; }
      else if (el.type === 'balcony') { ctx.strokeStyle = '#00e5ff'; ctx.lineWidth = 4; ctx.setLineDash([8, 4]); }
      else if (el.type === 'door') { ctx.strokeStyle = '#ffb300'; ctx.lineWidth = 4; }
      else if (el.type === 'door_open') { ctx.strokeStyle = '#ffe082'; ctx.lineWidth = 3; ctx.setLineDash([6, 4]); }
      else { ctx.strokeStyle = '#cfd8dc'; ctx.lineWidth = 3; }
      ctx.stroke(); ctx.setLineDash([]);

      const wallLenPx = Math.hypot(el.x2 - el.x1, el.y2 - el.y1);
      if (wallLenPx >= 35) {
        const midX = (el.x1 + el.x2) / 2;
        const midY = (el.y1 + el.y2) / 2;
        const lenM = (Math.hypot(pxToCm(el.x2 - el.x1), pxToCm(el.y2 - el.y1)) / 100).toFixed(2) + 'm';
        ctx.save();
        ctx.fillStyle = 'rgba(18, 18, 22, 0.82)';
        ctx.fillRect(midX - 19, midY - 8, 38, 15);
        ctx.fillStyle = '#cfd8dc';
        ctx.font = 'bold 10px sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText(lenM, midX, midY + 3);
        ctx.restore();
      }
    }
    if (isDrawing && startPos && currentPos) {
      if ((mode === 'furn' && activeFurnPreset === 'custom') || mode === 'zone') {
        const minX = Math.min(startPos.x, currentPos.x), minY = Math.min(startPos.y, currentPos.y);
        const w = Math.abs(currentPos.x - startPos.x), h = Math.abs(currentPos.y - startPos.y);
        ctx.fillStyle = (mode === 'zone') ? 'rgba(171, 71, 188, 0.22)' : 'rgba(0, 229, 255, 0.2)';
        ctx.fillRect(minX, minY, w, h);
        ctx.strokeStyle = (mode === 'zone') ? '#ce93d8' : '#00e5ff';
        ctx.lineWidth = 2;
        ctx.strokeRect(minX, minY, w, h);
      } else if (mode !== 'furn') {
        ctx.beginPath(); ctx.moveTo(startPos.x, startPos.y); ctx.lineTo(currentPos.x, currentPos.y);
        ctx.strokeStyle = '#00e5ff'; ctx.lineWidth = 3; ctx.stroke();
        const distCm = Math.round(Math.hypot(pxToCm(currentPos.x - startPos.x), pxToCm(currentPos.y - startPos.y)));
        ctx.fillStyle = 'rgba(0,0,0,0.85)'; ctx.fillRect(currentPos.x + 8, currentPos.y - 22, 62, 18);
        ctx.fillStyle = '#00e5ff'; ctx.font = 'bold 11px sans-serif'; ctx.textAlign = 'left'; ctx.fillText(distCm + ' cm', currentPos.x + 12, currentPos.y - 9);
      }
    }

    drawTrail();

    if (!mainRouterDisabled) {
      const alarm1 = (hits1 >= requiredHits);
      ctx.beginPath(); ctx.moveTo(routerPos.x, routerPos.y); ctx.lineTo(esp1Pos.x, esp1Pos.y);
      ctx.strokeStyle = alarm1 ? 'rgba(255, 23, 68, 0.85)' : 'rgba(0, 230, 118, 0.35)';
      ctx.lineWidth = alarm1 ? 5 : 2; ctx.setLineDash([8, 6]); ctx.stroke(); ctx.setLineDash([]);
    }

    for (let id = 2; id <= 9; id++) {
      const st = satStates[id];
      const sp = satPositions[id];
      const isMuted = !!disabledSats[id];
      if (st.paired || mode === ('esp' + id)) {
        if (!isMuted) {
          const satAlarm = (st.online && st.hits >= requiredHits);
          const targetPt = st.isEsp ? routerPos : esp1Pos;
          ctx.beginPath(); ctx.moveTo(targetPt.x, targetPt.y); ctx.lineTo(sp.x, sp.y);
          ctx.strokeStyle = satAlarm ? 'rgba(255, 23, 68, 0.85)' : (st.online ? 'rgba(0, 229, 255, 0.45)' : 'rgba(150, 150, 150, 0.2)');
          ctx.lineWidth = satAlarm ? 5 : 2; ctx.setLineDash([6, 6]); ctx.stroke(); ctx.setLineDash([]);

          if (st.isEsp && st.online) {
            const dAlarm = (st.dMot > threshold);
            ctx.beginPath(); ctx.moveTo(sp.x, sp.y); ctx.lineTo(esp1Pos.x, esp1Pos.y);
            ctx.strokeStyle = dAlarm ? 'rgba(255, 145, 0, 0.9)' : 'rgba(255, 145, 0, 0.25)';
            ctx.lineWidth = dAlarm ? 4 : 1.5; ctx.setLineDash([3, 5]); ctx.stroke(); ctx.setLineDash([]);
          }
        }
        let prefix = st.isEsp ? ('ESP-E' + (id - 1)) : ('R' + (id - 1) + ': ' + st.name);
        let label = st.paired ? prefix : ('Sat ' + (id - 1));
        if (st.paired && !st.online) label += ' (offline)';
        let markerColor = (isMuted || !st.online) ? '#555555' : (st.isEsp ? '#00e5ff' : '#00e676');
        if (isMuted) label += ' [AUS]';
        drawMarker(sp, markerColor, label);
      }
    }

    const tri = computeTriangulatedPoint();
    const lerpFactor = 1.0 - (smoothing * 0.9);
    if (tri) {
      spotAlpha = Math.min(1, spotAlpha + 0.18);
      spotPos.x += (tri.x - spotPos.x) * lerpFactor;
      spotPos.y += (tri.y - spotPos.y) * lerpFactor;
      spotPos.z += (tri.z - spotPos.z) * lerpFactor;
      const activeFloor = getFloorFromZ(spotPos.z);
      const activeZone = detectZoneAt(spotPos.x, spotPos.y, spotPos.z);
      lastTriggeredZone = (FLOOR_NAMES[String(activeFloor)] || ('E' + activeFloor)) + ': ' + activeZone;
      document.getElementById('floorVal').innerText = FLOOR_NAMES[String(activeFloor)] || ('Etage ' + activeFloor);
      document.getElementById('zoneVal').innerText = activeZone;
      document.getElementById('triPosVal').innerText = pxToCm(spotPos.x) + ' / ' + pxToCm(spotPos.y) + ' / H:' + Math.round(spotPos.z) + ' cm';
      playBeep(smoothMot1);
       } else {
      

    if (spotAlpha > 0.01) {


        document.getElementById('triPosVal').innerText = '--';
        document.getElementById('zoneVal').innerText = '--';
      }
    }

    if (spotAlpha > 0.01) {
      const rPulse = 38 + Math.sin(pulsePhase) * 7;
      const grad = ctx.createRadialGradient(spotPos.x, spotPos.y, 4, spotPos.x, spotPos.y, rPulse);
      grad.addColorStop(0, 'rgba(255, 23, 68, ' + (0.9 * spotAlpha) + ')');
      grad.addColorStop(0.5, 'rgba(255, 82, 82, ' + (0.45 * spotAlpha) + ')');
      grad.addColorStop(1, 'rgba(255, 23, 68, 0)');
      ctx.fillStyle = grad; ctx.beginPath(); ctx.arc(spotPos.x, spotPos.y, rPulse, 0, Math.PI * 2); ctx.fill();
      ctx.fillStyle = 'rgba(255, 255, 255, ' + spotAlpha + ')'; ctx.font = 'bold 12px sans-serif'; ctx.textAlign = 'center';
      ctx.fillText('BEWEGUNG (' + detectZoneAt(spotPos.x, spotPos.y) + ')', spotPos.x, spotPos.y - rPulse - 4);
    }

        drawMarker(routerPos, mainRouterDisabled ? '#555555' : '#2979ff', mainRouterName + (mainRouterDisabled ? ' [AUS]' : ''));
    drawMarker(esp1Pos, '#ff9100', 'Haupt-ESP32');

    if (mode === 'probe' && hoverPos && hoverPos.x >= 0 && hoverPos.x <= MAP_W && hoverPos.y >= 0 && hoverPos.y <= MAP_H) {
      const sources = getActiveTxSources();
      const roomH = parseInt(document.getElementById('zRoom').value) || 250;
      const sliceZ = currentFloor * roomH + 100;
      let bestSimRssi = -120;
      for (let s = 0; s < sources.length; s++) {
        const src = sources[s];
        const dist = Math.max(15, dist3D(src, { x: hoverPos.x, y: hoverPos.y, z: sliceZ }));
        const r = src.txRssi - (22 * Math.log10(dist / 25)) - calcWallLoss(src.x, src.y, hoverPos.x, hoverPos.y, src.z, sliceZ);
        if (r > bestSimRssi) bestSimRssi = r;
      }
      const boxW = 165, boxH = 42;
      const bx = (hoverPos.x + boxW + 15 > MAP_W) ? hoverPos.x - boxW - 10 : hoverPos.x + 12;
      const by = (hoverPos.y - boxH - 10 < 0) ? hoverPos.y + 12 : hoverPos.y - boxH - 8;
      ctx.fillStyle = 'rgba(15, 15, 20, 0.9)'; ctx.strokeStyle = '#00e5ff'; ctx.lineWidth = 1;
      ctx.fillRect(bx, by, boxW, boxH); ctx.strokeRect(bx, by, boxW, boxH);
      ctx.fillStyle = '#fff'; ctx.font = 'bold 11px sans-serif'; ctx.textAlign = 'left';
      ctx.fillText('X: ' + pxToCm(hoverPos.x) + ' cm | Y: ' + pxToCm(hoverPos.y) + ' cm', bx + 8, by + 16);
      ctx.fillStyle = bestSimRssi > -65 ? '#00e676' : (bestSimRssi > -78 ? '#ffea00' : '#ff5252');
      ctx.fillText('Best-Signal: ~' + Math.round(bestSimRssi) + ' dBm', bx + 8, by + 32);
    }

    ctx.restore();
  }


  function drawMarker(pos, color, label) {
    ctx.fillStyle = color; ctx.beginPath(); ctx.arc(pos.x, pos.y, 11, 0, Math.PI * 2); ctx.fill();
    ctx.strokeStyle = '#fff'; ctx.lineWidth = 2; ctx.stroke();
    ctx.fillStyle = '#fff'; ctx.font = 'bold 12px sans-serif'; ctx.textAlign = 'center';
    ctx.fillText(label, pos.x, pos.y - 16);
  }
  function getCanvasPos(e) {
    const rect = canvas.getBoundingClientRect();
    const clientX = e.touches ? e.touches[0].clientX : e.clientX;
    const clientY = e.touches ? e.touches[0].clientY : e.clientY;
    const rawX = (clientX - rect.left) * (canvas.width / rect.width) - MARGIN_L;
    const rawY = (clientY - rect.top) * (canvas.height / rect.height) - MARGIN_T;
    return { x: Math.max(0, Math.min(MAP_W, rawX)), y: Math.max(0, Math.min(MAP_H, rawY)) };
  }

     canvas.addEventListener('pointerdown', function(e) {
    if (is3DMode) {
      if (e.button === 2) {
        isPanning3D = true;
        panDragged3D = false;
        orbitLastX = e.clientX;
        orbitLastY = e.clientY;
        return;
      }
      isOrbiting = true;
      orbitLastX = e.clientX;
      orbitLastY = e.clientY;
      return;
    }
    if (e.button === 2) return;

    const pos = getCanvasPos(e);
    hoverPos = pos;
    if (mode === 'router') { routerPos.x = snapToGrid(pos.x); routerPos.y = snapToGrid(pos.y); needsWifiRecalc = true; needs3DStaticRedraw = true; }
    else if (mode === 'esp1') { esp1Pos.x = snapToGrid(pos.x); esp1Pos.y = snapToGrid(pos.y); needsWifiRecalc = true; needs3DStaticRedraw = true; }
    else if (mode.startsWith('esp')) {
      const id = parseInt(mode.replace('esp', ''));
      if (satPositions[id]) { satPositions[id].x = snapToGrid(pos.x); satPositions[id].y = snapToGrid(pos.y); needsWifiRecalc = true; needs3DStaticRedraw = true; }
    } else if (mode === 'furn') {
      if (activeFurnPreset && activeFurnPreset !== 'custom') {
        const p = FURN_PRESETS[activeFurnPreset];
        const wPx = cmToPx(p.w), dPx = cmToPx(p.d);
        const cx = snapToGrid(pos.x), cy = snapToGrid(pos.y);
        elements.push({ type: 'furn', floor: currentFloor, preset: activeFurnPreset, x1: cx - wPx / 2, y1: cy - dPx / 2, x2: cx + wPx / 2, y2: cy + dPx / 2, h: p.h, loss: p.loss, label: p.label, rot: 0, angleDeg: 0 });
        selectedFurnIdx = elements.length - 1;
        const angInp = document.getElementById('furnAngleInput');
        if (angInp) angInp.value = 0;
        needsWifiRecalc = true;
        needs3DStaticRedraw = true;
      } else {
        isDrawing = true;
        startPos = { x: snapToGrid(pos.x), y: snapToGrid(pos.y) };
        currentPos = startPos;
      }
    } else if (mode === 'probe') {
      const hitIdx = findBoxElementAt(pos.x, pos.y);
      selectedFurnIdx = hitIdx;
      const angInp = document.getElementById('furnAngleInput');
      if (angInp) angInp.value = (hitIdx !== -1) ? (elements[hitIdx].angleDeg || 0) : 0;
      if (hitIdx !== -1) {
        isDraggingFurn = true;
        dragOffset = { x: pos.x - elements[hitIdx].x1, y: pos.y - elements[hitIdx].y1 };
        document.getElementById('modeHint').innerText = (elements[hitIdx].label || 'Element') + ' ausgewaehlt (Ziehen = Verschieben, Rechtsklick = Drehen/Loeschen).';
      }
    } else {
      isDrawing = true;
      startPos = { x: snapToGrid(pos.x), y: snapToGrid(pos.y) };
      currentPos = startPos;
    }
  });

  canvas.addEventListener('pointermove', function(e) {
    if (is3DMode && isPanning3D) {
      const dx = e.clientX - orbitLastX;
      const dy = e.clientY - orbitLastY;
      if (Math.hypot(dx, dy) > 3) panDragged3D = true;
      panX3D += dx;
      panY3D += dy;
      orbitLastX = e.clientX;
      orbitLastY = e.clientY;
      needs3DStaticRedraw = true;
      return;
    }
    if (is3DMode && isOrbiting) {
      rotZ3D += (e.clientX - orbitLastX) * 0.008;
      tilt3D = Math.max(0.2, Math.min(1.25, tilt3D + (e.clientY - orbitLastY) * 0.008));
      orbitLastX = e.clientX;
      orbitLastY = e.clientY;
      needs3DStaticRedraw = true;
      return;
    }

    const pos = getCanvasPos(e);
    hoverPos = pos;
    if (isDraggingFurn && selectedFurnIdx >= 0) {
      const el = elements[selectedFurnIdx];
      const w = el.x2 - el.x1, h = el.y2 - el.y1;
      el.x1 = snapToGrid(pos.x - dragOffset.x);
      el.y1 = snapToGrid(pos.y - dragOffset.y);
      el.x2 = el.x1 + w;
      el.y2 = el.y1 + h;
      needsWifiRecalc = true;
      needs3DStaticRedraw = true;
    } else if (isDrawing) {
      currentPos = { x: snapToGrid(pos.x), y: snapToGrid(pos.y) };
    }
  });

  canvas.addEventListener('pointerup', function() {
    isPanning3D = false;
    isOrbiting = false;
    isDraggingFurn = false;
    if (!isDrawing || !startPos || !currentPos) return;
    isDrawing = false;
    if (startPos.x !== currentPos.x || startPos.y !== currentPos.y) {
      if (mode === 'furn') {
        elements.push({ type: 'furn', floor: currentFloor, preset: 'custom', x1: startPos.x, y1: startPos.y, x2: currentPos.x, y2: currentPos.y, h: 80, loss: 3.0, label: 'Moebel', rot: 0, angleDeg: 0 });
        selectedFurnIdx = elements.length - 1;
      } else if (mode === 'zone') {
        const zName = prompt('Name der Raumzone (z.B. Schreibtisch, Couch, Bett, Flur):', 'Zone ' + (elements.filter(e => e.type === 'zone').length + 1));
        if (zName && zName.trim().length > 0) {
          elements.push({ type: 'zone', floor: currentFloor, x1: startPos.x, y1: startPos.y, x2: currentPos.x, y2: currentPos.y, label: zName.trim() });
          selectedFurnIdx = elements.length - 1;
          document.getElementById('modeHint').innerText = 'Raumzone "' + zName.trim() + '" auf ' + (FLOOR_NAMES[String(currentFloor)] || ('Etage ' + currentFloor)) + ' erstellt!';
        }
      } else {
        elements.push({ type: mode, floor: currentFloor, x1: startPos.x, y1: startPos.y, x2: currentPos.x, y2: currentPos.y });
      }
      needsWifiRecalc = true;
      needs3DStaticRedraw = true;
    }

    startPos = null; currentPos = null;
  });


  canvas.addEventListener('wheel', function(e) {
    if (is3DMode) {
      e.preventDefault();
      const step = (e.deltaY < 0) ? 0.12 : -0.12;
      zoom3D = Math.max(0.4, Math.min(3.0, parseFloat((zoom3D + step).toFixed(2))));
      document.getElementById('btnZoomReset').innerText = Math.round(zoom3D * 100) + '%';
      needs3DStaticRedraw = true;
    }
  }, { passive: false });
  window.addEventListener('keydown', function(e) {
    if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
    if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'z') {
      e.preventDefault();
      undoLastElement();
      return;
    }
    if (e.key === 'Delete' || e.key === 'Backspace') {
      if (selectedFurnIdx >= 0 && selectedFurnIdx < elements.length) {
        const fName = elements[selectedFurnIdx].label || 'Element';
        elements.splice(selectedFurnIdx, 1);
        selectedFurnIdx = -1;
        needsWifiRecalc = true;
        needs3DStaticRedraw = true;
        document.getElementById('modeHint').innerText = fName + ' geloescht.';
      }
    } else if (e.key === 'r' || e.key === 'R') {
      rotateSelectedFurn();
    } else if (e.code === 'Space') {
      e.preventDefault();
      toggle3D();
    }
  });
  function clearElements() { elements = []; selectedFurnIdx = -1; needsWifiRecalc = true; needs3DStaticRedraw = true; }

  function undoLastElement() {
    if (elements.length === 0) {
      document.getElementById('modeHint').innerText = 'Nichts zum Rueckgaengig machen vorhanden.';
      return;
    }
    const removed = elements.pop();
    selectedFurnIdx = -1;
    needsWifiRecalc = true;
    needs3DStaticRedraw = true;
    document.getElementById('modeHint').innerText = 'Letztes Element (' + (removed.label || removed.type) + ') entfernt.';
  }

  let scopeHistory = [];
  function drawOscilloscope(currentVal, maxScale) {
    const sc = document.getElementById('scopeCanvas');
    if (!sc) return;
    const sCtx = sc.getContext('2d');
    const w = sc.width, h = sc.height;

    scopeHistory.push(currentVal);
    if (scopeHistory.length > 85) scopeHistory.shift();

    sCtx.clearRect(0, 0, w, h);
    const topVal = Math.max(threshold * 1.6, maxScale, 4.0);

    const threshY = h - Math.min(h - 4, Math.max(4, (threshold / topVal) * (h - 8) + 4));
    sCtx.strokeStyle = 'rgba(255, 145, 0, 0.65)';
    sCtx.lineWidth = 1;
    sCtx.setLineDash([4, 3]);
    sCtx.beginPath(); sCtx.moveTo(0, threshY); sCtx.lineTo(w, threshY); sCtx.stroke();
    sCtx.setLineDash([]);

    if (scopeHistory.length > 1) {
      sCtx.beginPath();
      for (let i = 0; i < scopeHistory.length; i++) {
        const x = (i / 84) * w;
        const y = h - Math.min(h - 3, Math.max(3, (scopeHistory[i] / topVal) * (h - 8) + 4));
        if (i === 0) sCtx.moveTo(x, y);
        else sCtx.lineTo(x, y);
      }
      const isOver = currentVal > threshold;
      sCtx.strokeStyle = isOver ? '#ff1744' : '#00e5ff';
      sCtx.lineWidth = 1.8;
      sCtx.stroke();
    }

    sCtx.fillStyle = '#888';
    sCtx.font = '9px sans-serif';
    sCtx.fillText('Schwelle: ' + threshold.toFixed(1), 4, Math.max(10, threshY - 2));
  }

  function configureWebhook() {
    fetch('/webhook').then(r => r.json()).then(d => {
      const cur = d.webhook || '';
      const next = prompt('Smart-Home Webhook URL (z.B. Home Assistant Trigger, leer lassen zum Deaktivieren):', cur);
      if (next !== null) {
        fetch('/webhook?url=' + encodeURIComponent(next.trim())).then(() => {
          document.getElementById('modeHint').innerText = next.trim() ? 'Webhook URL gespeichert!' : 'Webhook deaktiviert.';
        });
      }
    }).catch(() => {});
  }

  function loadBgImage(e) { const file = e.target.files[0]; if (!file) return; const reader = new FileReader(); reader.onload = function(ev) { const img = new Image(); img.onload = function() { bgImage = img; }; img.src = ev.target.result; }; reader.readAsDataURL(file); }
  function saveLayout() {
    localStorage.setItem('esp32_hybrid_radar_v1', JSON.stringify({
      canvasSize: document.getElementById('sizeSel').value, zoomLevel: zoomLevel,
      zRoom: parseInt(document.getElementById('zRoom').value) || 250,
      hm3dMode: document.getElementById('hm3dMode').value,
      hmRayCount: parseInt(document.getElementById('hmRayCount').value) || 48,
      hmFogAlpha: parseInt(document.getElementById('hmFogAlpha').value) || 9,
      hmSliceZ: parseInt(document.getElementById('hmSliceZ').value) || 100,
      wallAlpha: parseInt(document.getElementById('wallAlphaSlider').value) || 35,
      routerDirs: {
        1: document.getElementById('dirRouter').value,
        2: document.getElementById('dirEsp2').value, 3: document.getElementById('dirEsp3').value,
        4: document.getElementById('dirEsp4').value, 5: document.getElementById('dirEsp5').value,
        6: document.getElementById('dirEsp6').value, 7: document.getElementById('dirEsp7').value,
        8: document.getElementById('dirEsp8').value, 9: document.getElementById('dirEsp9').value
      },
      

      mainRouterDisabled: mainRouterDisabled,
      disabledSats: disabledSats,
      routerPos: routerPos, esp1Pos: esp1Pos, satPositions: satPositions, elements: elements,
      threshold: threshold, requiredHits: requiredHits, txPowerScale: txPowerScale,
      cmPerGrid: cmPerGrid, smoothing: smoothing, precisionLevel: precisionLevel
    }));
    document.getElementById('modeHint').innerText = 'Hybrid-Grundriss, Raumzonen & 3D-Einstellungen gespeichert!';
  }

  function loadLayout() {
    try {
      const data = JSON.parse(localStorage.getItem('esp32_hybrid_radar_v1') || localStorage.getItem('esp32_router_radar_v1'));
      if (!data) return;
      if (data.canvasSize) {
        const sizeEl = document.getElementById('sizeSel');
        sizeEl.value = data.canvasSize;
        if (sizeEl.selectedIndex === -1) sizeEl.value = '1240x840';
        updateCanvasSize();
      }
      if (data.zoomLevel) { zoomLevel = data.zoomLevel; applyZoom(); }
      if (data.zRoom) { document.getElementById('zRoom').value = data.zRoom; }
      if (data.hm3dMode) { document.getElementById('hm3dMode').value = data.hm3dMode; }
      if (data.hmRayCount) { document.getElementById('hmRayCount').value = data.hmRayCount; document.getElementById('hmRayVal').innerText = data.hmRayCount; }
      if (data.hmFogAlpha) { document.getElementById('hmFogAlpha').value = data.hmFogAlpha; document.getElementById('hmFogVal').innerText = data.hmFogAlpha; }
      if (data.hmSliceZ) { document.getElementById('hmSliceZ').value = data.hmSliceZ; document.getElementById('hmZVal').innerText = data.hmSliceZ; }
      if (data.wallAlpha) { document.getElementById('wallAlphaSlider').value = data.wallAlpha; document.getElementById('wallAlphaVal').innerText = data.wallAlpha; }
      if (data.routerDirs) {
        if (data.routerDirs[1] !== undefined) document.getElementById('dirRouter').value = data.routerDirs[1];
        for (let id = 2; id <= 9; id++) {
          const dEl = document.getElementById('dirEsp' + id);
          if (dEl && data.routerDirs[id] !== undefined) dEl.value = data.routerDirs[id];
        }
      }  
      if (data.mainRouterDisabled !== undefined) { mainRouterDisabled = data.mainRouterDisabled; }
      if (data.disabledSats) { disabledSats = data.disabledSats; }
      if (data.routerPos) { routerPos = Object.assign({ x: 150, y: 150, z: 100 }, data.routerPos); document.getElementById('zRouter').value = routerPos.z; }
      if (data.esp1Pos) { esp1Pos = Object.assign({ x: 600, y: 400, z: 80 }, data.esp1Pos); document.getElementById('zEsp1').value = esp1Pos.z; }
      if (data.satPositions) {
        for (let id = 2; id <= 9; id++) {
          if (data.satPositions[id]) {
            satPositions[id] = Object.assign(satPositions[id], data.satPositions[id]);
            const el = document.getElementById('zEsp' + id);
            if (el) el.value = satPositions[id].z;
          }
        }
      }
      if (data.elements) elements = data.elements;
      if (data.threshold) { threshold = data.threshold; document.getElementById('threshSlider').value = threshold; }
      if (data.requiredHits) { requiredHits = data.requiredHits; document.getElementById('debounceSlider').value = requiredHits; }
      if (data.txPowerScale) { txPowerScale = data.txPowerScale; document.getElementById('powerSlider').value = Math.round(txPowerScale * 100); }
      if (data.cmPerGrid) { cmPerGrid = data.cmPerGrid; document.getElementById('scaleSelect').value = cmPerGrid; }
      if (data.smoothing) { smoothing = data.smoothing; document.getElementById('smoothSlider').value = Math.round(smoothing * 100); }
      if (data.precisionLevel) { precisionLevel = data.precisionLevel; document.getElementById('precSlider').value = precisionLevel; }
      updateSettings();
      needsWifiRecalc = true;
      needs3DStaticRedraw = true;
    } catch (e) {}
  }

  function exportLayout() {
    saveLayout();
    const raw = localStorage.getItem('esp32_hybrid_radar_v1');
    const blob = new Blob([raw], { type: 'application/json' });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = 'esp32-raum-radar-v2-plan.json';
    a.click();
    URL.revokeObjectURL(a.href);
    document.getElementById('modeHint').innerText = 'Grundriss als JSON-Datei exportiert!';
  }

  function importLayout(e) {
    const file = e.target.files[0];
    if (!file) return;
    const reader = new FileReader();
    reader.onload = function(ev) {
      try {
        JSON.parse(ev.target.result);
        localStorage.setItem('esp32_hybrid_radar_v1', ev.target.result);
        loadLayout();
        needs3DStaticRedraw = true;
        document.getElementById('modeHint').innerText = 'Grundriss erfolgreich importiert!';
      } catch (err) {
        alert('Ungueltige JSON-Datei!');
      }
    };
    reader.readAsText(file);
    e.target.value = '';
  }

    function startPairing() { fetch('/pair').catch(() => {}); }

  // NEU: Auto-Positionierung anhand von Himmelsrichtung & RSSI
      function autoPositionRouters() {
    const refTx = -36 * txPowerScale;
    let placedCount = 0;

    // Eigene Ankerpunkte sammeln, damit Fremd-Router nicht direkt darauf gesetzt werden
    const ownNodes = [routerPos, esp1Pos];
    for (let k = 2; k <= 9; k++) {
      if (satStates[k] && satStates[k].paired && satStates[k].isEsp) {
        ownNodes.push(satPositions[k]);
      }
    }

    for (let id = 2; id <= 9; id++) {
      const st = satStates[id];
      // Haupt-Router und eigene ESP32-Satelliten bleiben fest!
      if (!st.paired || st.isEsp || !st.online || disabledSats[id]) continue;

      const anchors = [
        { pos: esp1Pos, rssi: st.rssi, weight: 1.2 }
      ];

      if (st.peerRssi && st.peerRssi.length === 8) {
        for (let p = 0; p < 8; p++) {
          const satSlotId = p + 2;
          const satInfo = satStates[satSlotId];
          const measuredRssi = st.peerRssi[p];
          if (satInfo && satInfo.paired && satInfo.isEsp && satInfo.online && measuredRssi < -10) {
            anchors.push({ pos: satPositions[satSlotId], rssi: measuredRssi, weight: 1.0 });
          }
        }
      }

      const dirEl = document.getElementById('dirEsp' + id);
      const manualDir = (dirEl && dirEl.value !== '') ? parseFloat(dirEl.value) : null;
      const prevX = satPositions[id].x;
      const prevY = satPositions[id].y;

      let bestX = prevX;
      let bestY = prevY;
      let minError = 999999;

      const step = 25;
      for (let gx = -150; gx <= MAP_W + 150; gx += step) {
        for (let gy = -150; gy <= MAP_H + 150; gy += step) {
          let totalErr = 0;

          // 1. Signalstärke- & Wanddämpfungs-Abgleich über alle ESPs
          for (let a = 0; a < anchors.length; a++) {
            const anc = anchors[a];
            const d3 = Math.max(25, dist3D(anc.pos, { x: gx, y: gy, z: satPositions[id].z || 150 }));
            const wLoss = calcWallLoss(anc.pos.x, anc.pos.y, gx, gy, anc.pos.z, satPositions[id].z || 150);
            const expectedRssi = refTx - (22 * Math.log10(d3 / 25)) - wLoss;
            const diff = expectedRssi - anc.rssi;
            totalErr += (diff * diff) * anc.weight;
          }

          // 2. Sanfte Trägheit zur bisherigen Position (verhindert unwillkürliches Springen bei RSSI-Rauschen)
          const moveDist = Math.hypot(gx - prevX, gy - prevY);
          totalErr += (moveDist / 120.0);

          // 3. Mindestabstand (75px) zu deinen eigenen Geräten einhalten
          for (let o = 0; o < ownNodes.length; o++) {
            const dOwn = Math.hypot(gx - ownNodes[o].x, gy - ownNodes[o].y);
            if (dOwn < 75) totalErr += (75 - dOwn) * 0.8;
          }

          // 4. Himmelsrichtung (falls rechts gewählt) oder Außenbereich-Tendenz bei schwachem Signal
          if (manualDir !== null && !isNaN(manualDir)) {
            const targetRad = ((manualDir - 90) * Math.PI) / 180;
            const ptRad = Math.atan2(gy - esp1Pos.y, gx - esp1Pos.x);
            let angleDiff = Math.abs(targetRad - ptRad);
            if (angleDiff > Math.PI) angleDiff = 2 * Math.PI - angleDiff;
            totalErr += (angleDiff * 12.0);
          } else if (anchors.length === 1 && st.rssi < -62) {
            // Bei schwachem Nachbar-Signal ohne 2. ESP eher Richtung Außenwand/Kartenrand tendieren
            const distToEdge = Math.min(gx + 150, MAP_W + 150 - gx, gy + 150, MAP_H + 150 - gy);
            totalErr += (distToEdge * 0.015);
          }

          if (totalErr < minError) {
            minError = totalErr;
            bestX = gx;
            bestY = gy;
          }
        }
      }

      const clampedX = Math.max(15, Math.min(MAP_W - 15, bestX));
      const clampedY = Math.max(15, Math.min(MAP_H - 15, bestY));
      satPositions[id].x = snapToGrid(clampedX);
      satPositions[id].y = snapToGrid(clampedY);
      placedCount++;
    }

    needsWifiRecalc = true;
    needs3DStaticRedraw = true;
    document.getElementById('modeHint').innerText = placedCount + ' Fremd-Router stabilisiert positioniert!';
  }



  function scanRoutersNow() {
    document.getElementById('modeHint').innerText = 'Scanne Umgebung nach WLAN-Routern (ca. 2 Sek)...';

    fetch('/scansats').then(() => {
      document.getElementById('modeHint').innerText = 'Router-Scan abgeschlossen!';
      needsWifiRecalc = true;
      needs3DStaticRedraw = true;
    }).catch(() => {});
  }
  function resetAllSats() {
    if (confirm('Alle gespeicherten Satelliten und Router loeschen?')) {
      fetch('/clearsats').then(() => {
        for (let id = 2; id <= 9; id++) { satStates[id].paired = false; satStates[id].online = false; }
        const bc = document.getElementById('satBadges');
        if (bc) delete bc.dataset.lastHtml;
        needsWifiRecalc = true;
        needs3DStaticRedraw = true;
      });
    }
  }
  function calibrateSensor() {
    isCalibrating = true; calibEndTime = Date.now() + 2500;
    document.getElementById('statusBar').className = 'status-bar calib';
    const badge = document.getElementById('statusBadge');
    badge.className = 'badge ok'; badge.style.background = '#00e5ff'; badge.style.color = '#000'; badge.innerText = 'KALIBRIERE...';
    fetch('/calibrate').then(r => r.json()).then(() => {
      calibDrop1Offset = drop1;
      for (let id = 2; id <= 9; id++) calibSatDropOffsets[id] = satStates[id].drop;
      smoothMot1 = 0; hits1 = 0;
      for (let id = 2; id <= 9; id++) { satStates[id].smoothMot = 0; satStates[id].hits = 0; satStates[id].dMot = 0; }
      motionTrail = []; spotAlpha = 0;
    }).catch(() => {});
  }
  function resetWifi() { if (confirm('WLAN-Daten wirklich loeschen?')) fetch('/resetwifi').then(() => alert('Neustart ins Setup-WLAN...')); }
  async function fetchData() {
    if (document.hidden) return;
    try {
      const res = await fetch('/data');
      const d = await res.json();
      if (Math.abs(d.rssi - liveRssi) >= 4) { needsWifiRecalc = true; needs3DStaticRedraw = true; }
      liveRssi = d.rssi;
      if (d.main_ssid) mainRouterName = d.main_ssid;
      drop1 = d.drop || 0;
      smoothMot1 = (smoothMot1 * 0.80) + (d.motion * 0.20);

      document.getElementById('rssiVal').innerText = d.rssi;
      document.getElementById('motVal').innerText = smoothMot1.toFixed(2) + (d.csi ? ' [CSI]' : '');

      const pBtn = document.getElementById('btnPair');
      if (d.pairing) { pBtn.classList.add('scanning'); pBtn.innerText = 'Suche ESP32...'; }
      else { pBtn.classList.remove('scanning'); pBtn.innerText = '+ ESP32 anlernen'; }

      if (!mainRouterDisabled && smoothMot1 > threshold) hits1 = Math.min(requiredHits + 2, hits1 + 1);
      else hits1 = Math.max(0, hits1 - 1);

      let mainClass = mainRouterDisabled ? 'badge muted' : 'badge ok';
      let badgeHtml = '<span class="' + mainClass + '" onclick="toggleRouterActive(1)" title="Klicken zum Ein-/Ausschalten">' + mainRouterName + '</span>';
      let maxMot = mainRouterDisabled ? 0 : smoothMot1, anySatAlarm = false;

      if (d.sats) {
        for (let i = 0; i < d.sats.length; i++) {
          const s = d.sats[i];
          const st = satStates[s.id];
          const isMuted = !!disabledSats[s.id];
          st.isEsp = s.is_esp;
          st.name = s.name || ('Sat ' + (s.id - 1));
          st.paired = s.paired; st.online = s.online; st.rssi = s.rssi; st.drop = s.drop;
          st.dRssi = s.d_rssi || -60; st.dMot = s.d_mot || 0;
          st.peerRssi = s.peer_rssi || [];
          const satOpt = document.getElementById('optEsp' + s.id);
          if (satOpt) {
            satOpt.innerText = s.paired ? (st.isEsp ? ('E' + (s.id - 1) + ' [ESP]') : ('R' + (s.id - 1) + ': ' + st.name)) : ('Sat ' + (s.id - 1));
          }
          if (s.online) {
            st.smoothMot = (st.smoothMot * 0.80) + (s.motion * 0.20);
            if (!isMuted && st.smoothMot > threshold) st.hits = Math.min(requiredHits + 2, st.hits + 1);
            else st.hits = Math.max(0, st.hits - 1);
            if (!isMuted && (st.hits >= requiredHits || (st.isEsp && st.dMot > threshold))) anySatAlarm = true;
            if (!isMuted && st.smoothMot > maxMot) maxMot = st.smoothMot;
            if (!isMuted && st.isEsp && st.dMot > maxMot) maxMot = st.dMot;
            let bClass = isMuted ? 'badge muted' : (st.isEsp ? 'badge esp' : 'badge ok');
            let tag = st.isEsp ? ('E' + (s.id - 1) + ' [ESP]') : ('R' + (s.id - 1) + ': ' + st.name);
            badgeHtml += '<span class="' + bClass + '" onclick="toggleRouterActive(' + s.id + ')" title="Klicken zum Ein-/Ausschalten">' + tag + ' (' + s.rssi + ' dBm | M:' + st.smoothMot.toFixed(1) + ')</span>';
          } else {
            st.hits = 0; st.smoothMot = 0; st.dMot = 0;
            if (s.paired) {
              let offTag = st.isEsp ? ('E' + (s.id - 1)) : ('R' + (s.id - 1) + ': ' + st.name);
              badgeHtml += '<span class="badge muted" onclick="toggleRouterActive(' + s.id + ')" title="Klicken zum Ein-/Ausschalten">' + offTag + ' OFFLINE</span>';
            }
          }
        }
      }

      const badgeContainer = document.getElementById('satBadges');
      if (badgeContainer.dataset.lastHtml !== badgeHtml) {
        badgeContainer.innerHTML = badgeHtml;
        badgeContainer.dataset.lastHtml = badgeHtml;
      }

      drawOscilloscope(maxMot, Math.max(...scopeHistory, maxMot));
      const bar = document.getElementById('statusBar'), badge = document.getElementById('statusBadge');
      if (isCalibrating) {
        if (Date.now() > calibEndTime) { isCalibrating = false; badge.style.background = ''; badge.style.color = ''; }
        else return;
      }

      var isAlarm = (!mainRouterDisabled && hits1 >= requiredHits) || anySatAlarm;
      if (isAlarm) {
        bar.className = 'status-bar alarm';
        badge.className = 'badge';
        badge.innerText = 'BEWEGUNG (' + maxMot.toFixed(1) + ')';
        if (Date.now() - lastWebhookClientCall > 10000) {
          lastWebhookClientCall = Date.now();
          fetch('/webhook?zone=' + encodeURIComponent(lastTriggeredZone || 'Raum')).catch(() => {});
        }
      } else {
        bar.className = 'status-bar';
        badge.className = 'badge ok';
        badge.innerText = 'RUHIG';
      }
    } catch (e) {}
  }

  loadLayout();
  setInterval(fetchData, 140);
  function animate() {
    if (!document.hidden) {
      pulsePhase += 0.15;
      drawRoom();
    }
    requestAnimationFrame(animate);
  }
  animate();
</script>
</body>
</html>
)rawliteral";
void updateDisplay() {
  if (millis() - lastDisplayUpdate < 400) return;
  lastDisplayUpdate = millis();
  lcd.setCursor(0, 0);
  if (!isConnected) {
    lcd.print("WLAN-Setup aktiv");
    lcd.setCursor(0, 1);
    lcd.print("IP: 192.168.4.1 ");
    return;
  }
  if (pairingMode && millis() < pairingEndTime) {
    lcd.print("ESP32 suchen... ");
    lcd.setCursor(0, 1);
    int rest = (pairingEndTime - millis()) / 1000;
    String line2 = "Noch " + String(rest) + " Sek...   ";
    lcd.print(line2.substring(0, 16));
    return;
  }
  bool alarm = (currentVariance > 2.2);
  int onlineEsp = 0, onlineRouter = 0;
  for (int i = 0; i < MAX_SATS; i++) {
    if (sats[i].active && sats[i].lastSeen > 0 && (millis() - sats[i].lastSeen < 18000)) {
      if (sats[i].isEspNode) onlineEsp++;
      else onlineRouter++;
      if (sats[i].motion > 2.2 || (sats[i].isEspNode && sats[i].directMotion > 2.2)) alarm = true;
    }
  }
  if (alarm) {
    lcd.print("!! BEWEGUNG !!  ");
  } else {
    lcd.print("Status: RUHIG   ");
  }
  lcd.setCursor(0, 1);
  if ((millis() / 3000) % 2 == 0) {
    String line2 = "R:" + String(currentRssi) + " E:" + String(onlineEsp) + " AP:" + String(onlineRouter) + "   ";
    lcd.print(line2.substring(0, 16));
    } else {
    String ipStr = (standaloneMode ? "192.168.4.1" : WiFi.localIP().toString()) + "                ";
    lcd.print(ipStr.substring(0, 16));
  }
}

void sendProgmemChunked(const char* progmemStr) {
  esp_wifi_set_promiscuous(false);
  esp_wifi_set_csi(false);

  size_t totalLen = strlen_P(progmemStr);
  WiFiClient client = server.client();

  // HTTP-Header manuell und sauber senden
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: text/html; charset=utf-8");
  client.println("Access-Control-Allow-Origin: *");
  client.print("Content-Length: ");
  client.println(totalLen);
  client.println("Connection: close");
  client.println();

  // Direkt in 1024-Byte-Blöcken aus PROGMEM in den TCP-Stream schreiben
  const size_t chunkSize = 1024;
  uint8_t buf[chunkSize];
  size_t offset = 0;

  while (offset < totalLen && client.connected()) {
    size_t toSend = min(chunkSize, totalLen - offset);
    memcpy_P(buf, progmemStr + offset, toSend);
    client.write(buf, toSend);
    offset += toSend;
    delay(1);
  }
  client.flush();

  if (isConnected || standaloneMode) {
    esp_wifi_set_promiscuous(true);
    if (hasRouterBssid) esp_wifi_set_csi(true);
  }
}


void handleRoot() {
  Serial.println("[HTTP] Anfrage auf / eingegangen");
  if (isConnected || standaloneMode) {
    sendProgmemChunked(index_html);
  } else {
    sendProgmemChunked(setup_html);
  }
  Serial.println("[HTTP] Seite fertig gesendet");
}



void startAPMode() {
  isConnected = false;
  WiFi.disconnect(true);
  delay(200);
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(ap_ssid, ap_pass);
}
void startStandaloneMode() {
  standaloneMode = true;
  isConnected = true;
  hasRouterBssid = false;
  WiFi.disconnect(true);
  delay(200);
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(ap_ssid, ap_pass);
  delay(300);

  if (esp_now_init() == ESP_OK) {
    esp_now_register_recv_cb(onDataRecv);
  }

  autoDiscoverRouters(); // Scannt umliegende WLAN-Router als Signalquellen
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_promiscuous_rx_cb(&e1PromiscuousCb);
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Eigenstaendig AN");
  lcd.setCursor(0, 1);
  lcd.print("IP: 192.168.4.1 ");
  delay(1500);
}


void checkBootButton() {
  if (digitalRead(RADAR_BOOT_PIN) == LOW) {
    if (bootPressStart == 0) {
      bootPressStart = millis();
      bootHandled = false;
    } else if (!bootHandled && (millis() - bootPressStart > 3000)) {
      bootHandled = true;
      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print("WLAN-Reset...   ");
      lcd.setCursor(0, 1);
      lcd.print("Starte Setup-AP ");
      prefs.begin("wifi-cfg", false);
      prefs.clear();
      prefs.end();
      delay(1200);
      ESP.restart();
    }
  } else {
    if (bootPressStart != 0 && !bootHandled && (millis() - bootPressStart > 80)) {
      // Kurzer Tastendruck: Umschalten in den eigenständigen Offline-Radar-Modus
      if (!standaloneMode) {
        startStandaloneMode();
      } else {
        ESP.restart();
      }
    }
    bootPressStart = 0;
    bootHandled = false;
  }
}
String storedSsid = "";
String storedPass = "";
unsigned long lastReconnectAttempt = 0;
bool wasDisconnected = false;

void handleWiFiReconnect() {
  if (standaloneMode || storedSsid.length() == 0) return;
  if (WiFi.status() == WL_CONNECTED) {
    isConnected = true;
    if (wasDisconnected) {
      wasDisconnected = false;
      if (WiFi.BSSID()) {
        memcpy(routerBssid, WiFi.BSSID(), 6);
        hasRouterBssid = true;
      }
      esp_wifi_set_promiscuous(true);
      esp_wifi_set_promiscuous_rx_cb(&e1PromiscuousCb);
      esp_wifi_set_csi(true);
      Serial.println("[WiFi] Reconnect erfolgreich - CSI & Sniffer reaktiviert!");
    }
    return;
  }
  wasDisconnected = true;
  if (millis() - lastReconnectAttempt < 15000) return;
  lastReconnectAttempt = millis();

  Serial.println("[WiFi] Verbindung verloren - versuche Reconnect zu: " + storedSsid);
  lcd.setCursor(0, 0);
  lcd.print("WLAN Reconnect..");
  WiFi.disconnect();
  delay(100);
  WiFi.begin(storedSsid.c_str(), storedPass.c_str());
}


void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n--- ESP32 STARTET ---");

  pinMode(RADAR_BOOT_PIN, INPUT_PULLUP);
  Wire.begin(21, 22);
  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0);
  lcd.print("ESP32 Hybrid-Rad");
  lcd.setCursor(0, 1);
  lcd.print("Starte WLAN...  ");

  prefs.begin("wifi-cfg", true);
  storedSsid = prefs.getString("ssid", "");
  storedPass = prefs.getString("pass", "");
  webhookUrl = prefs.getString("webhook", "");
  prefs.end();

  if (storedSsid.length() > 0) {
    storedSsid.trim();
    WiFi.onEvent(onWiFiEvent);

    bool connectedOk = false;
    for (int attempt = 1; attempt <= 3; attempt++) {
      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print("WLAN Versuch " + String(attempt) + "/3");
      lcd.setCursor(0, 1);
      lcd.print(storedSsid.substring(0, 16));

      WiFi.disconnect(true);
      delay(250);
      WiFi.mode(WIFI_STA);
      WiFi.setSleep(false);
      WiFi.setTxPower(WIFI_POWER_13dBm);
      delay(200);

      Serial.printf("Verbinde mit '%s' (Versuch %d/3)...\n", storedSsid.c_str(), attempt);
      WiFi.begin(storedSsid.c_str(), storedPass.c_str());

      // Speedport-PMF & WPA2/WPA3-Unterstützung aktivieren
      wifi_config_t conf;
      esp_wifi_get_config(WIFI_IF_STA, &conf);
      conf.sta.pmf_cfg.capable = true;
      conf.sta.pmf_cfg.required = false;
      conf.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
      esp_wifi_set_config(WIFI_IF_STA, &conf);

      unsigned long startAttempt = millis();
      while (WiFi.status() != WL_CONNECTED && millis() - startAttempt < 15000) {
        delay(500);
        Serial.print(".");
      }

      if (WiFi.status() == WL_CONNECTED) {
        connectedOk = true;
        break;
      }
      Serial.println("\nVersuch " + String(attempt) + " fehlgeschlagen (Status: " + String(WiFi.status()) + ")");
      delay(1500);
    }

    if (connectedOk) {
      isConnected = true;
      MDNS.begin("esp32-scanner");
      Serial.println("\nVerbunden! IP: " + WiFi.localIP().toString());
      loadSatellites();

      if (esp_now_init() == ESP_OK) {
        esp_now_register_recv_cb(onDataRecv);
        uint8_t bcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
        esp_now_peer_info_t bcastPeer = {};
        memcpy(bcastPeer.peer_addr, bcast, 6);
        bcastPeer.channel = 0;
        bcastPeer.ifidx = WIFI_IF_STA;
        bcastPeer.encrypt = false;
        esp_now_add_peer(&bcastPeer);

        for (int i = 0; i < MAX_SATS; i++) {
          if (sats[i].active && sats[i].isEspNode) {
            esp_now_peer_info_t peerInfo;
            memset(&peerInfo, 0, sizeof(peerInfo));
            memcpy(peerInfo.peer_addr, sats[i].mac, 6);
            peerInfo.channel = 0;
            peerInfo.ifidx = WIFI_IF_STA;
            peerInfo.encrypt = false;
            esp_now_add_peer(&peerInfo);
          }
        }
        Serial.println("ESP-NOW Hybrid-Empfaenger aktiv!");
      }

      delay(500);
      autoDiscoverRouters();

      memcpy(routerBssid, WiFi.BSSID(), 6);
      hasRouterBssid = true;
      esp_wifi_set_promiscuous(true);
      esp_wifi_set_promiscuous_rx_cb(&e1PromiscuousCb);

      wifi_csi_config_t csi_config = {
        .lltf_en = true,
        .htltf_en = true,
        .stbc_htltf2_en = true,
        .ltf_merge_en = true,
        .channel_filter_en = true,
        .manu_scale = false,
        .shift = false
      };
      if (esp_wifi_set_csi_config(&csi_config) == ESP_OK) {
        esp_wifi_set_csi_rx_cb(&wifiCsiCallback, NULL);
        esp_wifi_set_csi(true);
        Serial.println("ESP-CSI & Hybrid-Radar aktiv!");
      }
    } else {
      Serial.println("\nAlle 3 Verbindungsversuche fehlgeschlagen! Starte Setup-AP...");
      startAPMode();
    }
  } else {
    startAPMode();
  }

  server.on("/", handleRoot);
  server.on("/data", HTTP_GET, handleData);
  server.on("/data", HTTP_OPTIONS, handleOptions);
  server.on("/calibrate", HTTP_GET, handleCalibrate);
  server.on("/calibrate", HTTP_OPTIONS, handleOptions);
  server.on("/scan", HTTP_GET, handleScan);
  server.on("/savewifi", HTTP_POST, handleSaveWifi);
  server.on("/resetwifi", HTTP_GET, handleResetWifi);
  server.on("/resetwifi", HTTP_OPTIONS, handleOptions);
  server.on("/standalone", HTTP_GET, handleStandalone);
  server.on("/pair", HTTP_GET, handlePairStart);
  server.on("/scansats", HTTP_GET, handleScanSats);
  server.on("/clearsats", HTTP_GET, handleClearSats);
  server.on("/webhook", HTTP_GET, handleWebhook);
  server.on("/webhook", HTTP_OPTIONS, handleOptions);
  server.begin();
}

void loop() {
  handleWiFiReconnect();
  updateMotionSensor();
  updateMultiChannelRouters();
  if (pendingSave) {
    pendingSave = false;
    saveSatellites();
  }
  updateDisplay();
  server.handleClient();
  delay(2);
  checkBootButton();
}














