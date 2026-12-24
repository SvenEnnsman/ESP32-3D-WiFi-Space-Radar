#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Preferences.h>

#define ONBOARD_LED 2          // Falls es ein ESP32-C3 SuperMini ist, hier 8 eintragen!
#define ONBOARD_LED_ON  HIGH   // Falls sie dauerhaft leuchtet, hier LOW und unten HIGH eintragen
#define ONBOARD_LED_OFF LOW

Preferences prefs;

typedef struct __attribute__((packed)) struct_message {
  int id;
  int rssi;
  float motion;
  float drop;
} struct_message;

// Kompaktes ESP-NOW-Paket für Nachbar-Router-Messwerte (msgType = 77)
typedef struct __attribute__((packed)) struct_scan_report {
  uint8_t msgType;        // 77 = Nachbar-Router-Report
  uint8_t satId;          // ID dieses Satelliten (2..9)
  uint8_t targetBssid[6]; // MAC/BSSID des gescannten Nachbar-Routers
  int8_t rssi;            // Gemessener RSSI an diesem Satelliten
} struct_scan_report;

struct_message txData;
struct_message rxData;

uint8_t masterMac[6];
uint8_t routerBssid[6];
bool hasRouterBssid = false;
bool isPaired = false;
int mySatId = 0;
int targetChannel = 1;

volatile int latestSniffRssi = -60;
const int SAMPLE_SIZE = 20;
const int CSI_SUBS = 24;
int rssiSamples[SAMPLE_SIZE];
float csiAmpHistory[CSI_SUBS][SAMPLE_SIZE];
float csiPhaseHistory[CSI_SUBS][SAMPLE_SIZE];
volatile float latestCsiAmp[CSI_SUBS] = {0};
volatile float latestCsiPhaseDiff[CSI_SUBS] = {0};
volatile bool hasCsiData = false;

int sampleIdx = 0;
bool bufFull = false;
float baseRssi = -55.0;
float smoothVar = 0.0;
float smoothDrop = 0.0;
unsigned long lastSampleMs = 0;
unsigned long lastSendMs = 0;
unsigned long lastNeighborScanMs = 0;
unsigned long bootTimeMs = 0;
bool bootFlagCleared = false;

// Variablen fuer die LED-Rueckmeldung
volatile unsigned long lastAckMs = 0;
volatile int calibBlinkSteps = 0;
volatile unsigned long lastCalibStepMs = 0;
unsigned long lastHeartbeatMs = 0;
unsigned long heartbeatEndMs = 0;

void satCsiCallback(void *ctx, wifi_csi_info_t *data) {
  if (!data || !data->buf || data->len < 56) return;
  if (hasRouterBssid && memcmp(data->mac, routerBssid, 6) != 0) return;

  int8_t *buf = data->buf;
  int pairs = data->len / 2;
  float prevAngle = 0.0f;

  for (int i = 0; i < CSI_SUBS; i++) {
    int subIdx = i + 4;
    if (subIdx < pairs) {
      float imag = (float)buf[subIdx * 2];
      float real = (float)buf[subIdx * 2 + 1];
      float amp = sqrtf(real * real + imag * imag);
      latestCsiAmp[i] = (latestCsiAmp[i] * 0.65f) + (amp * 0.35f);

      // Phasendifferenz zum Nachbar-Subcarrier für Präsenz- & Atem-Erkennung
      float angle = atan2f(imag, real);
      if (i > 0) {
        float dPhi = angle - prevAngle;
        while (dPhi > 3.14159f) dPhi -= 6.28318f;
        while (dPhi < -3.14159f) dPhi += 6.28318f;
        latestCsiPhaseDiff[i] = (latestCsiPhaseDiff[i] * 0.70f) + (dPhi * 0.30f);
      }
      prevAngle = angle;
    }
  }
  hasCsiData = true;
}

void wifiPromiscuousCb(void* buf, wifi_promiscuous_pkt_type_t type) {
  if (type != WIFI_PKT_MGMT) return;
  const wifi_promiscuous_pkt_t* pkt = (wifi_promiscuous_pkt_t*)buf;
  const uint8_t* payload = pkt->payload;
  if (payload[0] != 0x80) return;

  if (hasRouterBssid) {
    if (memcmp(payload + 10, routerBssid, 6) == 0 && memcmp(payload + 16, routerBssid, 6) == 0) {
      int r = pkt->rx_ctrl.rssi;
      if (r > -95 && r < -15) latestSniffRssi = r;
    }
  }
}

void enableCsiAndSniffer() {
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_promiscuous_rx_cb(&wifiPromiscuousCb);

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
    esp_wifi_set_csi_rx_cb(&satCsiCallback, NULL);
    esp_wifi_set_csi(true);
  }
}

void OnDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  if (status == ESP_NOW_SEND_SUCCESS) {
    lastAckMs = millis();
  }
}

void OnDataRecv(const esp_now_recv_info_t * info, const uint8_t *incomingData, int len) {
  if (len == sizeof(rxData)) {
    memcpy(&rxData, incomingData, sizeof(rxData));

    // Pairing-Bestaetigung vom Haupt-ESP32 (alle 8 Slots: ID 2..9)
    if (rxData.id >= 2 && rxData.id <= 9) {
      memcpy(masterMac, info->src_addr, 6);
      mySatId = rxData.id;
      targetChannel = rxData.rssi;
      isPaired = true;
      lastAckMs = millis();

      esp_wifi_set_channel(targetChannel, WIFI_SECOND_CHAN_NONE);

      prefs.begin("sat-cfg", false);
      prefs.putBool("paired", true);
      prefs.putInt("id", mySatId);
      prefs.putInt("ch", targetChannel);
      prefs.putBytes("mac", masterMac, 6);
      prefs.end();

      esp_now_peer_info_t peerInfo;
      memset(&peerInfo, 0, sizeof(peerInfo));
      memcpy(peerInfo.peer_addr, masterMac, 6);
      peerInfo.channel = targetChannel;
      peerInfo.ifidx = WIFI_IF_STA;
      peerInfo.encrypt = false;
      esp_now_del_peer(masterMac);
      esp_now_add_peer(&peerInfo);

      heartbeatEndMs = millis() + 2000;
      lastHeartbeatMs = millis();

      Serial.print("Angelernt als Satellit E");
      Serial.print(mySatId - 1);
      Serial.print(" auf Kanal ");
      Serial.println(targetChannel);
    }
    // Kalibrier-Befehl vom Haupt-ESP32 (ID 88)
    else if (rxData.id == 88 && isPaired && memcmp(info->src_addr, masterMac, 6) == 0) {
      for (int i = 0; i < SAMPLE_SIZE; i++) {
        rssiSamples[i] = latestSniffRssi;
        for (int s = 0; s < CSI_SUBS; s++) {
          csiAmpHistory[s][i] = latestCsiAmp[s];
          csiPhaseHistory[s][i] = latestCsiPhaseDiff[s];
        }
      }
      baseRssi = latestSniffRssi;
      smoothVar = 0.0;
      smoothDrop = 0.0;
      lastAckMs = millis();

      calibBlinkSteps = 10;
      lastCalibStepMs = 0;
      Serial.println("Kalibrier-Befehl empfangen -> 5x Blinken!");
    }
  }
}

// Scannt umliegende WLAN-Router und sendet deren RSSI-Werte zur Triangulation an den Haupt-ESP32
void reportNeighborRouters() {
  if (!isPaired || calibBlinkSteps > 0) return;
  if (millis() - lastNeighborScanMs < 6000) return;
  lastNeighborScanMs = millis();

  esp_wifi_set_promiscuous(false);
  esp_wifi_set_csi(false);
  int n = WiFi.scanNetworks(false, true, false, 70);

  if (n > 0) {
    struct_scan_report rep;
    rep.msgType = 77;
    rep.satId = (uint8_t)mySatId;

    int sent = 0;
    for (int i = 0; i < n && sent < 10; i++) {
      if (WiFi.channel(i) > 13) continue;
      uint8_t* bssid = WiFi.BSSID(i);
      if (!bssid) continue;
      if (hasRouterBssid && memcmp(bssid, routerBssid, 6) == 0) continue;

      memcpy(rep.targetBssid, bssid, 6);
      rep.rssi = (int8_t)WiFi.RSSI(i);
      esp_now_send(masterMac, (uint8_t *)&rep, sizeof(rep));
      sent++;
      delay(4);
    }
  }
  WiFi.scanDelete();

  // Nach dem Scan sofort wieder auf den Heimatkanal des Haupt-ESP32 zurueckschalten & CSI aktivieren
  esp_wifi_set_channel(targetChannel, WIFI_SECOND_CHAN_NONE);
  enableCsiAndSniffer();
}

void updateStatusLed() {
  unsigned long now = millis();

  if (calibBlinkSteps > 0) {
    if (now - lastCalibStepMs >= 180) {
      lastCalibStepMs = now;
      digitalWrite(ONBOARD_LED, (calibBlinkSteps % 2 == 1) ? ONBOARD_LED_ON : ONBOARD_LED_OFF);
      calibBlinkSteps--;
    }
    return;
  }

  bool connectedToMaster = (lastAckMs > 0) && (now - lastAckMs < 5000);

  if (connectedToMaster) {
    if (now - lastHeartbeatMs >= 30000) {
      lastHeartbeatMs = now;
      heartbeatEndMs = now + 2000;
    }

    if (now < heartbeatEndMs) {
      digitalWrite(ONBOARD_LED, ONBOARD_LED_ON);
    } else {
      digitalWrite(ONBOARD_LED, ONBOARD_LED_OFF);
    }
  } else {
    digitalWrite(ONBOARD_LED, ONBOARD_LED_OFF);
  }
}

void setup() {
  Serial.begin(115200);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  WiFi.setSleep(false);
  delay(150);

  // Doppel-Reset-Pruefung (2x kurz hintereinander Reset druecken loescht Pairing)
  prefs.begin("sat-cfg", false);
  bool doubleReset = prefs.getBool("rst_flag", false);
  if (doubleReset) {
    prefs.clear();
    Serial.println("Doppel-Reset erkannt: Pairing-Speicher geloescht!");
  } else {
    prefs.putBool("rst_flag", true);
  }
  isPaired = prefs.getBool("paired", false);
  mySatId = prefs.getInt("id", 0);
  targetChannel = prefs.getInt("ch", 1);
  if (isPaired) prefs.getBytes("mac", masterMac, 6);
  prefs.end();
  bootTimeMs = millis();

  // Staerkstes 2.4-GHz-Router-Signal & Kanal suchen
  int n = WiFi.scanNetworks();
  int bestRssi = -100;
  for (int i = 0; i < n; i++) {
    if (WiFi.channel(i) <= 13 && WiFi.RSSI(i) > bestRssi) {
      bestRssi = WiFi.RSSI(i);
      if (!isPaired) targetChannel = WiFi.channel(i);
      memcpy(routerBssid, WiFi.BSSID(i), 6);
      hasRouterBssid = true;
      latestSniffRssi = bestRssi;
      baseRssi = bestRssi;
    }
  }
  WiFi.scanDelete();

  esp_wifi_set_channel(targetChannel, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW Fehler");
    return;
  }
  esp_now_register_send_cb(OnDataSent);
  esp_now_register_recv_cb(OnDataRecv);

  uint8_t bcast[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  esp_now_peer_info_t bPeer;
  memset(&bPeer, 0, sizeof(bPeer));
  memcpy(bPeer.peer_addr, bcast, 6);
  bPeer.channel = 0;
  bPeer.ifidx = WIFI_IF_STA;
  bPeer.encrypt = false;
  esp_now_add_peer(&bPeer);

  if (isPaired) {
    esp_now_peer_info_t mPeer;
    memset(&mPeer, 0, sizeof(mPeer));
    memcpy(mPeer.peer_addr, masterMac, 6);
    mPeer.channel = targetChannel;
    mPeer.ifidx = WIFI_IF_STA;
    mPeer.encrypt = false;
    esp_now_add_peer(&mPeer);
    lastAckMs = millis();
    heartbeatEndMs = millis() + 2000;
    lastHeartbeatMs = millis();
    enableCsiAndSniffer();
    Serial.print("Bereits gepairt als E");
    Serial.println(mySatId - 1);
  } else {
    Serial.print("Nicht gepairt - suche Master ab Kanal ");
    Serial.println(targetChannel);
  }

  pinMode(ONBOARD_LED, OUTPUT);
  digitalWrite(ONBOARD_LED, ONBOARD_LED_OFF);
}
void loop() {
  if (!bootFlagCleared && millis() - bootTimeMs > 2500) {
    bootFlagCleared = true;
    prefs.begin("sat-cfg", false);
    prefs.putBool("rst_flag", false);
    prefs.end();
  }

  // Pairing-Modus: LED blinkt langsam (0,5s Takt) -> zeigt an, dass Satellit NICHT gekoppelt ist
  if (!isPaired) {
    digitalWrite(ONBOARD_LED, ((millis() / 500) % 2) ? ONBOARD_LED_ON : ONBOARD_LED_OFF);

    uint8_t bcast[6];
    memset(bcast, 0xFF, 6);
    txData.id = 99;
    txData.rssi = targetChannel;
    txData.motion = 0;
    txData.drop = 0;
    esp_now_send(bcast, (uint8_t *)&txData, sizeof(txData));
    delay(250);
    if (!isPaired) {
      targetChannel = (targetChannel % 13) + 1;
      esp_wifi_set_channel(targetChannel, WIFI_SECOND_CHAN_NONE);
    } else {
      enableCsiAndSniffer();
    }
    return;
  }

  updateStatusLed();
  reportNeighborRouters();

  if (millis() - lastSampleMs < 40) {
    delay(2);
    return;
  }
  lastSampleMs = millis();

  int r = latestSniffRssi;
  if (bufFull) {
    if (r > baseRssi + 8) r = (int)baseRssi + 8;
    if (r < baseRssi - 8) r = (int)baseRssi - 8;
  }

  rssiSamples[sampleIdx] = r;
  for (int s = 0; s < CSI_SUBS; s++) {
    csiAmpHistory[s][sampleIdx] = hasCsiData ? latestCsiAmp[s] : 0.0f;
    csiPhaseHistory[s][sampleIdx] = hasCsiData ? latestCsiPhaseDiff[s] : 0.0f;
  }
  sampleIdx++;
  if (sampleIdx >= SAMPLE_SIZE) { sampleIdx = 0; bufFull = true; }
  if (!bufFull) { baseRssi = r; return; }

  float sum = 0;
  for (int i = 0; i < SAMPLE_SIZE; i++) sum += rssiSamples[i];
  float mean = sum / SAMPLE_SIZE;

  float sqSum = 0;
  for (int i = 0; i < SAMPLE_SIZE; i++) sqSum += pow(rssiSamples[i] - mean, 2);
  float rssiVar = sqSum / SAMPLE_SIZE;

  // CSI-Amplitude und CSI-Phasendifferenz (Präsenz) auswerten
  float csiAmpVar = 0.0f;
  float csiPhaseVar = 0.0f;
  if (hasCsiData) {
    for (int s = 0; s < CSI_SUBS; s++) {
      float aSum = 0.0f;
      for (int i = 0; i < SAMPLE_SIZE; i++) aSum += csiAmpHistory[s][i];
      float aMean = aSum / SAMPLE_SIZE;
      float aSq = 0.0f;
      for (int i = 0; i < SAMPLE_SIZE; i++) {
        float d = csiAmpHistory[s][i] - aMean;
        aSq += d * d;
      }
      csiAmpVar += (aSq / SAMPLE_SIZE);
    }
    csiAmpVar = (csiAmpVar / CSI_SUBS) * 0.55f;

    for (int s = 1; s < CSI_SUBS; s++) {
      float pSum = 0.0f;
      for (int i = 0; i < SAMPLE_SIZE; i++) pSum += csiPhaseHistory[s][i];
      float pMean = pSum / SAMPLE_SIZE;
      float pSq = 0.0f;
      for (int i = 0; i < SAMPLE_SIZE; i++) {
        float dp = csiPhaseHistory[s][i] - pMean;
        pSq += dp * dp;
      }
      csiPhaseVar += (pSq / SAMPLE_SIZE);
    }
    csiPhaseVar = (csiPhaseVar / (CSI_SUBS - 1)) * 14.0f;
  }

  float grossVar = max(rssiVar, (rssiVar * 0.4f) + csiAmpVar);
  float combinedVar = max(grossVar, csiPhaseVar);

  if (grossVar < 1.2) baseRssi = (baseRssi * 0.95) + (mean * 0.05);
  float rawDrop = abs(baseRssi - r);

  smoothVar = (smoothVar * 0.6) + (combinedVar * 0.4);
  smoothDrop = (smoothDrop * 0.6) + (rawDrop * 0.4);

  if (millis() - lastSendMs >= 80) {
    lastSendMs = millis();
    txData.id = mySatId;
    txData.rssi = r;
    txData.motion = smoothVar;
    txData.drop = smoothDrop;
    esp_now_send(masterMac, (uint8_t *)&txData, sizeof(txData));
  }
}

