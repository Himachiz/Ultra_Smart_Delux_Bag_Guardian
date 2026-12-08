/*
  ===================== GATEWAY NODE (v2 - FastAPI Backend) =====================
  Board     : ESP32 DevKit V1  (Tools > Board > "ESP32 Dev Module")
  IMPORTANT : Tools > Partition Scheme > "No OTA (2MB APP/2MB SPIFFS)"
  Library   : PubSubClient (by Nick O'Leary) - Library Manager
  Core      : "esp32 by Espressif Systems" 3.x (Boards Manager)

  Connected Hardware on this Gateway:
    - Link from other ESP32   RX=GPIO19  (other ESP32 TX -> GPIO19 here)
    - Microphone INMP441      I2S0  SCK=GPIO26, WS=GPIO25, SD=GPIO27
    - Speaker + MAX98357A     I2S1  BCLK=GPIO16, LRC=GPIO17, DIN=GPIO4
    - Light Sensor KY-018     S=GPIO34 (ADC1 = works while Wi-Fi is active)
    - Vibration Motor         IN=GPIO13 (HIGH=ON, LOW=OFF)

  What it does:
    - Receives sensor batches from the other ESP32 on GPIO19.
    - Reads local KY-018 light sensor on GPIO34.
    - Publishes sensor + light telemetry every 5 s to NETPIE (@shadow/data/update)
      and listens for commands on @msg/bag/<DEVICE_NAME>/cmd (and shadow commands).
    - Records microphone audio to LittleFS (/rec/*.wav) and sends it via HTTPS POST
      with `x-api-key` to your FastAPI backend (NOT to NETPIE).
    - If verification FAILS (train=0, wrong speaker or wrong word), backend returns
      `audio/wav`, which this Gateway saves and plays immediately on the speaker.
    - If verification SUCCEEDS (`X-Verified: true`), backend returns JSON and stays silent.

  Commands (from NETPIE or Serial Monitor @ 115200 baud):
    JSON form                                   short text form
    {"cmd":"record","action":"start"}           record start
    {"cmd":"record","action":"stop"}            record stop
    {"cmd":"sound","action":"play","file":"x"}  sound play verified.wav
    {"cmd":"sound","action":"stop"}             sound stop
    {"cmd":"sound","action":"delete","file":"x"}sound delete verified.wav
    {"cmd":"volume","value":60}                 volume 60
    {"cmd":"vibration","action":"on"}           vibration on
    {"cmd":"vibration","action":"off"}          vibration off
    {"cmd":"alert","action":"off","value":"light"}  alert off light   (gps|ultrasonic|light|gyro|all)
    {"cmd":"alert","action":"on","value":"all"}     alert on all
    {"cmd":"alert","action":"reset"}                alert reset        (re-lock GPS home here)
    {"cmd":"discord","action":"test"}               discord test       (send test notification to Discord)
    {"cmd":"status"}                            status

  ALERT CONDITIONS (any one hit => play sound + vibrate motor + notify Discord):
    1. GPS         moved more than 5 m from the first GPS fix after boot
    2. Ultrasonic  distance above 19 cm
    3. Light       above 22 %
    4. Gyro        combined x/y/z rotation speed above 200 deg/s (massive change)

  Serial Monitor shortcuts:
    h = help   t = test speaker tone   r = record start/stop   v = vibration on/off
    g = re-lock GPS home here          d = test Discord alert  l = list files   s = status now
*/

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <PubSubClient.h>
#include <LittleFS.h>
#include <ESP_I2S.h>
#include <time.h>
#include <math.h>
#include <stdarg.h>
#include <freertos/stream_buffer.h>
#include "config.h"
#include "smartbag_ca.h"
#include <limits.h>

// E5: optional overrides for a private/custom CA in config.h.
#ifndef NETPIE_ROOT_CA
#define NETPIE_ROOT_CA SMARTBAG_CA_BUNDLE
#endif
#ifndef BACKEND_ROOT_CA
#define BACKEND_ROOT_CA SMARTBAG_CA_BUNDLE
#endif
// Optional direct Discord incoming webhook in config.h (#define DISCORD_WEBHOOK_URL "https://discord.com/api/webhooks/...").
// If left empty, alerts are forwarded via Backend POST /alert (which uses DISCORD_WEBHOOK_URL in backend/.env).
#ifndef DISCORD_WEBHOOK_URL
#define DISCORD_WEBHOOK_URL ""
#endif
// Keep the supplied broker and port; optional verified TLS is explicit, never automatic.
#ifndef SMARTBAG_MQTT_TLS
#define SMARTBAG_MQTT_TLS 1
#endif

// =====================================================================
// ============== SETTINGS (Credentials loaded from config.h) ==========
// =====================================================================
const char *DEVICE_NAME = "gateway01";
const char *TIMEZONE = "ICT-7";           // Thailand UTC+7

const int DEFAULT_VOLUME = 55;            // 0..100 at power-on
const int MAX_VOLUME = 80;                // Safe cap for USB power
const uint32_t MAX_RECORD_SECONDS = 5;    // 5s clip matches ECAPA-TDNN + Whisper backend
const int MIC_GAIN = 4;                   // Raise if quiet, lower if clipping
const bool LIGHT_INVERTED = true;         // KY-018: raw ADC drops when brighter
const bool WIFI_LOW_POWER = false;        // Full Wi-Fi TX power so HTTPS WAV uploads don't drop mid-stream

// ---- Alert conditions: any hit => play sound + vibrate ----
const float GEOFENCE_RADIUS_M = 5.0f;     // 1. GPS: max distance from the first fix after boot
const float ULTRA_MAX_CM = 19.0f;         // 2. Ultrasonic: alert when distance is above this
const float LIGHT_MAX_PERCENT = 22.0f;    // 3. Light: alert when brightness is above this
const float GYRO_MAX_DPS = 200.0f;        // 4. Gyro: alert when sqrt(x^2+y^2+z^2) peak is above this (sensor max ~433)
const uint32_t ALERT_REPEAT_MS = 5000;    // While a condition stays true, sound + vibration repeat this often
const uint32_t DISCORD_COOLDOWN_MS = 10000; // Min gap between Discord notifications for the same condition type

// ===================== PINS =====================
const int LINK_RX_PIN = 19;               // <- Other ESP32 TX connected to GPIO19
const int LINK_TX_PIN = 21;               // E4: ACK -> sensor node GPIO21 RX

const int MIC_SCK_PIN = 26;
const int MIC_WS_PIN = 25;
const int MIC_SD_PIN = 27;

const int SPK_BCLK_PIN = 16;
const int SPK_LRC_PIN = 17;
const int SPK_DIN_PIN = 4;

const int LIGHT_PIN = 34;
const int VIBRATION_PIN = 13;             // Vibration motor output (HIGH = ON, LOW = OFF)

// ===================== CONSTANTS =====================
const uint32_t MIC_SAMPLE_RATE = 16000;
const uint32_t REC_BYTES_PER_SEC = MIC_SAMPLE_RATE * 2;   // 16-bit mono PCM
const size_t FS_RESERVE_BYTES = 64 * 1024;

const uint32_t SENSOR_TIMEOUT_MS = 5000;
const uint32_t SHADOW_INTERVAL_MS = 5000;

const size_t NAME_LEN = 48;
const size_t MAX_SOUND_NAME = 40;
const char *TEST_TONE = "__tone";
const char *VERIFIED_SOUND_FILE = "verified.wav";

// ===================== NETWORK =====================
#if SMARTBAG_MQTT_TLS
WiFiClientSecure mqttNet;
#else
WiFiClient mqttNet; // Original transport; matches supplied config.h (1883).
#endif
PubSubClient mqtt(mqttNet);
char topicCmd[64];
char topicStatus[64];
uint32_t lastWifiAttemptMs = 0;
uint32_t lastMqttAttemptMs = 0;
bool mqttWasConnected = false;

// ===================== SHARED STATE =====================
portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;
char lastError[64] = "";
char lastRecording[NAME_LEN] = "";
char lastBackendResult[32] = "none";
char currentRecording[NAME_LEN] = "";
char speakerFile[NAME_LEN] = "";

struct EventMsg { char json[220]; };
QueueHandle_t eventQueue;
volatile bool shadowDirty = true;

// ===================== AUDIO =====================
I2SClass mic(I2S_NUM_0);
I2SClass speaker(I2S_NUM_1);
bool micReady = false;
bool fsReady = false;

portMUX_TYPE micMux = portMUX_INITIALIZER_UNLOCKED;
double micSumSq = 0;
uint32_t micCount = 0;
double micRms = 0;

enum RecState { REC_IDLE, REC_RECORDING, REC_SAVING };
volatile RecState recState = REC_IDLE;
volatile bool recStartReq = false;
volatile bool recStopReq = false;
volatile bool recCapture = false;
volatile uint32_t recStartMs = 0;
volatile uint32_t recDroppedBytes = 0;
StreamBufferHandle_t recStream;

struct WavInfo { uint32_t rate; uint16_t channels, bits; uint32_t dataOffset, dataSize; };

QueueHandle_t playQueue;                  // Holds 1 filename (newest request wins)
volatile bool speakerStopReq = false;
volatile bool speakerPlaying = false;
volatile int volumePercent = DEFAULT_VOLUME;

enum TransferState { XFER_IDLE, XFER_SENDING };
volatile TransferState transferState = XFER_IDLE;
volatile bool audioTransferBusy = false;
volatile bool uploadKick = true;
volatile int pendingUploads = 0;

// ===================== OTHER ESP32 SENSOR DATA (PIN 19) =====================
struct SensorBatch {
  unsigned long nodeId, seq;
  bool legacy;
  int gpsConnected, gpsFix;
  double lat, lon;
  float altM, speedKmh;
  int satsUsed, satsView;
  int imuOk;
  float ax, ay, az, gx, gy, gz, accelPeak, gyroPeak;
  float distMin, distAvg;
  int distHits;
  unsigned long vibration;
};
SensorBatch lastBatch = {};
bool sensorConnected = false;
uint32_t lastBatchMs = 0;
unsigned long badLines = 0;
char linkLine[340];
struct NodeState { SensorBatch latest; uint32_t seenMs; unsigned long uniqueCount, duplicates; bool seen; };
// IDs 1..8 physical; 9 and 10 reserved for explicitly simulated nodes.
NodeState nodes[11] = {};
bool simulateNodes = false;
uint32_t lastSimMs = 0;
unsigned long simSeq = 0;
bool linkOverflow = false;
size_t linkLen = 0;

// 5-second aggregation window for NETPIE shadow
uint32_t winBatches = 0, winImu = 0, winDist = 0;
float winAx = 0, winAy = 0, winAz = 0, winGx = 0, winGy = 0, winGz = 0;
float winAccelPeak = 0, winGyroPeak = 0, winDistMin = -1, winDistAvgSum = 0;
unsigned long winVibration = 0;

// ===================== LOCAL LIGHT, VIBRATION MOTOR & SERIAL =====================
int lightRaw = 0;
float lightPercent = 0;
uint32_t lastLightMs = 0;
uint32_t lastShadowMs = 0;
volatile bool vibrationMotorOn = false;
uint32_t motorOnMs=0;

// ===================== ALERT CONDITIONS =====================
enum AlertKind { ALERT_GPS, ALERT_ULTRA, ALERT_LIGHT, ALERT_GYRO, ALERT_COUNT };
const char *const ALERT_NAMES[ALERT_COUNT] = {"gps", "ultrasonic", "light", "gyro"};
// Consecutive readings needed before firing (GPS drifts a few meters, so it needs more).
const uint8_t ALERT_CONFIRM[ALERT_COUNT] = {3, 2, 2, 1};
bool alertEnabled[ALERT_COUNT] = {true, true, true, true};
bool alertActive[ALERT_COUNT] = {};
uint8_t alertHits[ALERT_COUNT] = {};
uint32_t alertLastMs[ALERT_COUNT] = {};
uint32_t discordLastMs[ALERT_COUNT] = {};
bool homeLocked = false;
double homeLat = 0.0, homeLon = 0.0;
float geofenceDistM = 0.0f;

struct AlertNotifyMsg {
  int kind;       // 0..3 = ALERT_GPS..ALERT_GYRO, -1 = manual test
  float value;
  float limit;
  double lat;
  double lon;
  uint8_t retries;
};
QueueHandle_t alertNotifyQueue = nullptr;
bool sendDiscordAlertNotification(const AlertNotifyMsg &msg);
char serialLine[96];
size_t serialLen = 0;
uint32_t serialLastByteMs = 0;

// =====================================================================
// Small helpers
// =====================================================================
void sendAck(unsigned long nodeId, unsigned long seq, bool legacy) {
  char body[32];
  if (legacy) snprintf(body,sizeof(body),"A,%lu",seq);
  else snprintf(body, sizeof(body), "A,%lu,%lu", nodeId, seq);
  uint8_t sum=0; for (const char *p=body; *p; ++p) sum ^= (uint8_t)*p;
  Serial2.printf("%s*%02X\n", body, sum);
}
void setText(char *dst, size_t size, const char *src) {
  portENTER_CRITICAL(&stateMux);
  strlcpy(dst, src, size);
  portEXIT_CRITICAL(&stateMux);
}

void getText(char *out, size_t size, const char *src) {
  portENTER_CRITICAL(&stateMux);
  strlcpy(out, src, size);
  portEXIT_CRITICAL(&stateMux);
}

void postEvent(const char *fmt, ...) {
  EventMsg m;
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(m.json, sizeof(m.json), fmt, ap);
  va_end(ap);
  Serial.printf("[event] %s\n", m.json);
  xQueueSend(eventQueue, &m, 0);
  shadowDirty = true;
}

void reportError(const char *reason) {
  setText(lastError, sizeof(lastError), reason);
  postEvent("{\"event\":\"error\",\"reason\":\"%s\"}", reason);
}

void appendf(char *buf, size_t cap, size_t &len, const char *fmt, ...) {
  if (len + 1 >= cap) return;
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf + len, cap - len, fmt, ap);
  va_end(ap);
  if (n > 0) len = min(cap - 1, len + (size_t)n);
}

bool isSet(const char *value) { return value && strcmp(value, "...") != 0 && value[0] != '\0'; }
bool wifiConfigured() { return isSet(ssid); }
bool netpieConfigured() { return isSet(mqtt_Client) && isSet(mqtt_username); }
bool backendConfigured() {
  return strncmp(backend_url, "https://", 8) == 0 &&
         isSet(backend_pass);
}
bool discordDirectConfigured() {
  return strncmp(DISCORD_WEBHOOK_URL, "https://", 8) == 0;
}
bool discordAlertConfigured() {
  return discordDirectConfigured() || backendConfigured();
}

bool endsWithNoCase(const char *s, const char *suffix) {
  size_t a = strlen(s), b = strlen(suffix);
  return a >= b && strcasecmp(s + a - b, suffix) == 0;
}

bool cleanSoundName(const char *in, char *out, size_t outSize) {
  size_t n = 0;
  for (const char *p = in; *p; p++) {
    char c = *p;
    if (!(isalnum((unsigned char)c) || c == '_' || c == '-' || c == '.')) return false;
    if (n + 1 >= outSize) return false;
    out[n++] = c;
  }
  out[n] = '\0';
  if (n == 0 || strstr(out, "..") || out[0] == '.') return false;
  if (!endsWithNoCase(out, ".wav")) {
    if (n + 5 > outSize) return false;
    strcat(out, ".wav");
  }
  return strlen(out) <= MAX_SOUND_NAME;
}

void soundPath(const char *name, char *out, size_t size) { snprintf(out, size, "/snd/%s", name); }

size_t fsFreeBytes() {
  if (!fsReady) return 0;
  size_t total = LittleFS.totalBytes(), used = LittleFS.usedBytes();
  return used < total ? total - used : 0;
}

void putLE16(uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; }
void putLE32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = v >> (8 * i); }
uint16_t getLE16(const uint8_t *p) { return p[0] | (p[1] << 8); }
uint32_t getLE32(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }

void buildWavHeader(uint8_t *h, uint32_t dataBytes) {
  memcpy(h, "RIFF", 4);
  putLE32(h + 4, 36 + dataBytes);
  memcpy(h + 8, "WAVEfmt ", 8);
  putLE32(h + 16, 16);
  putLE16(h + 20, 1);                       // PCM
  putLE16(h + 22, 1);                       // Mono
  putLE32(h + 24, MIC_SAMPLE_RATE);
  putLE32(h + 28, REC_BYTES_PER_SEC);
  putLE16(h + 32, 2);
  putLE16(h + 34, 16);
  memcpy(h + 36, "data", 4);
  putLE32(h + 40, dataBytes);
}

// Accepts 16-bit PCM WAV, mono or stereo, 8000..48000 Hz.
bool parseWav(File &f, WavInfo &w) {
  uint8_t h[12];
  size_t fileSize = f.size();
  f.seek(0);
  if (f.read(h, 12) != 12 || memcmp(h, "RIFF", 4) || memcmp(h + 8, "WAVE", 4)) return false;
  bool haveFmt = false;
  uint16_t format = 0;
  uint32_t pos = 12;
  while (pos + 8 <= fileSize) {
    uint8_t ch[8];
    f.seek(pos);
    if (f.read(ch, 8) != 8) return false;
    uint32_t size = getLE32(ch + 4);
    if (!memcmp(ch, "fmt ", 4)) {
      uint8_t b[16];
      if (size < 16 || f.read(b, 16) != 16) return false;
      format = getLE16(b);
      w.channels = getLE16(b + 2);
      w.rate = getLE32(b + 4);
      w.bits = getLE16(b + 14);
      haveFmt = true;
    } else if (!memcmp(ch, "data", 4)) {
      w.dataOffset = pos + 8;
      uint32_t available = (uint32_t)fileSize - w.dataOffset;
      w.dataSize = size < available ? size : available;
      return haveFmt && (format == 1 || format == 0xFFFE) && w.bits == 16 &&
             (w.channels == 1 || w.channels == 2) && w.rate >= 8000 && w.rate <= 48000;
    }
    pos += 8 + size + (size & 1);
  }
  return false;
}

// Tiny reader for flat JSON fields (used for NETPIE commands & backend JSON responses)
bool jsonValue(const char *json, const char *key, char *out, size_t size) {
  char pattern[32];
  snprintf(pattern, sizeof(pattern), "\"%s\"", key);
  const char *p = strstr(json, pattern);
  if (!p) return false;
  p += strlen(pattern);
  while (*p == ' ') p++;
  if (*p != ':') return false;
  p++;
  while (*p == ' ') p++;
  size_t n = 0;
  if (*p == '"') {
    p++;
    while (*p && *p != '"' && n + 1 < size) out[n++] = *p++;
  } else {
    while (*p && *p != ',' && *p != '}' && *p != ' ' && n + 1 < size) out[n++] = *p++;
  }
  out[n] = '\0';
  return n > 0;
}

// =====================================================================
// Local Light Sensor (KY-018 on GPIO 34) & Vibration Motor (GPIO 12)
// =====================================================================
void readLight() {
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) sum += analogRead(LIGHT_PIN);
  lightRaw = sum / 8;
  lightPercent = lightRaw * 100.0f / 4095.0f;
  if (LIGHT_INVERTED) lightPercent = 100.0f - lightPercent;
}

void setVibrationMotor(bool on) {
  vibrationMotorOn = on;
  if(on) motorOnMs=millis();
  digitalWrite(VIBRATION_PIN, on ? HIGH : LOW);
  Serial.printf("Vibration motor (GPIO %d): %s\n", VIBRATION_PIN, on ? "ON" : "OFF");
  postEvent("{\"event\":\"vibration_motor\",\"state\":\"%s\"}", on ? "on" : "off");
}

// =====================================================================
// Alert engine: GPS > 5 m, ultrasonic > 19 cm, light > 22 %, gyro massive change.
// Any hit => play sound + vibrate motor; repeats every ALERT_REPEAT_MS while still true.
// =====================================================================
double gpsDistanceMeters(double lat1, double lon1, double lat2, double lon2) {
  const double R = 6371000.0;  // Earth radius in meters (double keeps sub-meter precision)
  const double D2R = M_PI / 180.0;
  double dLat = (lat2 - lat1) * D2R, dLon = (lon2 - lon1) * D2R;
  double a = sin(dLat * 0.5) * sin(dLat * 0.5) +
             cos(lat1 * D2R) * cos(lat2 * D2R) * sin(dLon * 0.5) * sin(dLon * 0.5);
  return R * 2.0 * atan2(sqrt(a), sqrt(1.0 - a));
}

float alertLimit(int k) {
  switch (k) {
    case ALERT_GPS: return GEOFENCE_RADIUS_M;
    case ALERT_ULTRA: return ULTRA_MAX_CM;
    case ALERT_LIGHT: return LIGHT_MAX_PERCENT;
    default: return GYRO_MAX_DPS;
  }
}

// Plays /snd/verified.wav (the sound set in the backend) if it is stored, else a 440 Hz tone.
void playAlertSound() {
  if (speakerPlaying) return;
  char name[NAME_LEN], path[64];
  strlcpy(name, VERIFIED_SOUND_FILE, sizeof(name));
  soundPath(name, path, sizeof(path));
  if (!fsReady || !LittleFS.exists(path)) strlcpy(name, TEST_TONE, sizeof(name));
  xQueueOverwrite(playQueue, name);
}

void queueDiscordAlert(int k, float value, float limit, double lat = 0.0, double lon = 0.0) {
  if (!alertNotifyQueue) return;
  AlertNotifyMsg msg = {k, value, limit, lat, lon, 0};
  if (xQueueSend(alertNotifyQueue, &msg, 0) != pdTRUE) {
    AlertNotifyMsg oldest;
    xQueueReceive(alertNotifyQueue, &oldest, 0);
    xQueueSend(alertNotifyQueue, &msg, 0);
  }
}

void fireAlert(int k, float value, bool notifyDiscord) {
  setVibrationMotor(true);   // loop() switches it off again after 2 s
  playAlertSound();
  float lim = alertLimit(k);
  Serial.printf("ALERT [%s] value=%.2f limit=%.1f (discord=%d)\n",
                ALERT_NAMES[k], value, lim, (int)notifyDiscord);
  if (k == ALERT_GPS) {
    postEvent("{\"event\":\"alert\",\"type\":\"gps\",\"value\":%.2f,\"limit\":%.1f,\"lat\":%.6f,\"lon\":%.6f}",
              value, lim, lastBatch.lat, lastBatch.lon);
    if (notifyDiscord) queueDiscordAlert(k, value, lim, lastBatch.lat, lastBatch.lon);
  } else {
    postEvent("{\"event\":\"alert\",\"type\":\"%s\",\"value\":%.2f,\"limit\":%.1f}",
              ALERT_NAMES[k], value, lim);
    if (notifyDiscord) queueDiscordAlert(k, value, lim);
  }
}

void clearAlert(int k, float value) {
  alertActive[k] = false;
  alertHits[k] = 0;
  Serial.printf("ALERT CLEAR [%s] value=%.2f\n", ALERT_NAMES[k], value);
  postEvent("{\"event\":\"alert_clear\",\"type\":\"%s\",\"value\":%.2f}", ALERT_NAMES[k], value);
}

void evaluateAlert(int k, bool violated, float value) {
  if (!alertEnabled[k]) {
    alertHits[k] = 0;
    if (alertActive[k]) clearAlert(k, value);
    return;
  }
  if (!violated) {
    alertHits[k] = 0;
    if (alertActive[k]) clearAlert(k, value);
    return;
  }
  if (alertHits[k] < 255) alertHits[k]++;
  if (alertHits[k] < ALERT_CONFIRM[k]) return;
  uint32_t now = millis();
  bool newlyAppeared = !alertActive[k];
  if (newlyAppeared || now - alertLastMs[k] >= ALERT_REPEAT_MS) {
    alertActive[k] = true;
    alertLastMs[k] = now;
    bool notifyDiscord = newlyAppeared &&
                         (discordLastMs[k] == 0 || now - discordLastMs[k] >= DISCORD_COOLDOWN_MS);
    if (notifyDiscord) discordLastMs[k] = now ? now : 1;
    fireAlert(k, value, notifyDiscord);
    shadowDirty = true;
  }
}

bool validGps(const SensorBatch &b) {
  return b.gpsFix && (fabs(b.lat) > 0.0001 || fabs(b.lon) > 0.0001);
}

void lockGpsHome(const SensorBatch &b) {
  homeLat = b.lat; homeLon = b.lon; homeLocked = true; geofenceDistM = 0.0f;
  alertHits[ALERT_GPS] = 0; alertActive[ALERT_GPS] = false;
  Serial.printf("GPS home locked at %.6f, %.6f (limit %.1f m)\n", homeLat, homeLon, GEOFENCE_RADIUS_M);
  postEvent("{\"event\":\"gps_home_locked\",\"lat\":%.6f,\"lon\":%.6f,\"radius_m\":%.1f}", homeLat, homeLon, GEOFENCE_RADIUS_M);
  shadowDirty = true;
}

// Re-lock the 5 m center at the current position (or wait for the next fix).
void resetGpsHome() {
  alertHits[ALERT_GPS] = 0; alertActive[ALERT_GPS] = false; geofenceDistM = 0.0f;
  if (sensorConnected && validGps(lastBatch)) lockGpsHome(lastBatch);
  else { homeLocked = false; Serial.println("GPS home cleared - will lock on the next GPS fix."); }
  shadowDirty = true;
}

// Called once per new batch from sensor node 1 (about once per second).
void evaluateBatchAlerts(const SensorBatch &b) {
  if (validGps(b)) {
    if (!homeLocked) lockGpsHome(b);           // first fix after boot = home
    else {
      geofenceDistM = (float)gpsDistanceMeters(homeLat, homeLon, b.lat, b.lon);
      evaluateAlert(ALERT_GPS, geofenceDistM > GEOFENCE_RADIUS_M, geofenceDistM);
    }
  }
  if (b.distHits > 0) evaluateAlert(ALERT_ULTRA, b.distAvg > ULTRA_MAX_CM, b.distAvg);
  if (b.imuOk) evaluateAlert(ALERT_GYRO, b.gyroPeak > GYRO_MAX_DPS, b.gyroPeak);
}

// Sensor node went offline: drop its stale alert state without firing anything.
void resetSensorAlerts() {
  const int kinds[] = {ALERT_GPS, ALERT_ULTRA, ALERT_GYRO};
  for (int k : kinds) { alertHits[k] = 0; alertActive[k] = false; }
}

// "all" or one of ALERT_NAMES. Returns ALERT_COUNT for all, -1 for unknown.
int alertIndex(const char *name) {
  if (!name[0] || strcasecmp(name, "all") == 0) return ALERT_COUNT;
  for (int k = 0; k < ALERT_COUNT; k++) if (strcasecmp(name, ALERT_NAMES[k]) == 0) return k;
  if (strcasecmp(name, "ultra") == 0 || strcasecmp(name, "distance") == 0) return ALERT_ULTRA;
  return -1;
}

// =====================================================================
// UART protocol v3: B,<node_id>,<seq>,...*XX; both boards must use v3.
// =====================================================================
bool parseBatch(char *line, SensorBatch &b) {
  memset(&b, 0, sizeof(b));
  if (line[0] == 'B') {
    char *star = strrchr(line, '*');
    if (!star || strlen(star + 1) != 2 || !isxdigit((unsigned char)star[1]) || !isxdigit((unsigned char)star[2])) return false;
    uint8_t sum = 0;
    for (char *p = line; p < star; p++) sum ^= (uint8_t)*p;
    if (sum != (uint8_t)strtoul(star + 1, nullptr, 16)) return false;
    *star = '\0';
    int end = -1;
    int got = sscanf(line,
                     "B,%lu,%lu,G,%d,%d,%lf,%lf,%f,%f,%d,%d,I,%d,%f,%f,%f,%f,%f,%f,%f,%f,U,%f,%f,%d,V,%lu%n",
                     &b.nodeId, &b.seq, &b.gpsConnected, &b.gpsFix, &b.lat, &b.lon, &b.altM, &b.speedKmh,
                     &b.satsUsed, &b.satsView, &b.imuOk, &b.ax, &b.ay, &b.az, &b.gx, &b.gy, &b.gz,
                     &b.accelPeak, &b.gyroPeak, &b.distMin, &b.distAvg, &b.distHits, &b.vibration, &end);
    if (got != 23) {
      memset(&b,0,sizeof(b)); end=-1;
      got=sscanf(line,"B,%lu,G,%d,%d,%lf,%lf,%f,%f,%d,%d,I,%d,%f,%f,%f,%f,%f,%f,%f,%f,U,%f,%f,%d,V,%lu%n",
        &b.seq,&b.gpsConnected,&b.gpsFix,&b.lat,&b.lon,&b.altM,&b.speedKmh,&b.satsUsed,&b.satsView,&b.imuOk,&b.ax,&b.ay,&b.az,&b.gx,&b.gy,&b.gz,&b.accelPeak,&b.gyroPeak,&b.distMin,&b.distAvg,&b.distHits,&b.vibration,&end);
      if(got!=22) return false;
      b.nodeId=1; b.legacy=true; got=23;
    }
    return got == 23 && end >= 0 && line[end] == 0 && b.nodeId >= 1 && b.nodeId <= 10 &&
      isfinite(b.lat) && isfinite(b.lon) && isfinite(b.altM) && isfinite(b.speedKmh) &&
      isfinite(b.ax) && isfinite(b.ay) && isfinite(b.az) && isfinite(b.gx) && isfinite(b.gy) && isfinite(b.gz) &&
      isfinite(b.accelPeak) && isfinite(b.gyroPeak) && isfinite(b.distMin) && isfinite(b.distAvg);
  }
  return false;
}

void addToWindow(const SensorBatch &b) {
  winBatches++;
  winVibration += b.vibration;
  if (b.imuOk) {
    winImu++;
    winAx += b.ax; winAy += b.ay; winAz += b.az;
    winGx += b.gx; winGy += b.gy; winGz += b.gz;
    winAccelPeak = max(winAccelPeak, b.accelPeak);
    winGyroPeak = max(winGyroPeak, b.gyroPeak);
  }
  if (b.distHits > 0) {
    winDist++;
    winDistAvgSum += b.distAvg;
    if (winDistMin < 0 || b.distMin < winDistMin) winDistMin = b.distMin;
  }
}

void resetWindow() {
  winBatches = winImu = winDist = 0;
  winAx = winAy = winAz = winGx = winGy = winGz = 0;
  winAccelPeak = winGyroPeak = 0;
  winDistMin = -1;
  winDistAvgSum = 0;
  winVibration = 0;
}

// One receiver for physical UART and explicit synthetic test frames.
void acceptBatch(SensorBatch &b, bool simulated) {
  if (b.nodeId < 1 || b.nodeId > 10 || (simulated && b.nodeId < 9) || (!simulated && b.nodeId > 8)) { ++badLines; return; }
  NodeState &st = nodes[b.nodeId];
  st.seenMs = millis();
  bool duplicate = st.seen && st.latest.seq == b.seq;
  if (duplicate) ++st.duplicates;
  else { st.latest = b; st.seen = true; ++st.uniqueCount; }
  if (!simulated) sendAck(b.nodeId, b.seq, b.legacy);
  Serial.printf("[NODE] id=%lu seq=%lu source=%s %s unique=%lu duplicate=%lu\n", b.nodeId,b.seq,simulated?"SIM":"UART",duplicate?"DUPLICATE":"ACCEPT",st.uniqueCount,st.duplicates);
  // Preserve the existing dashboard's unprefixed fields for primary node 1 only.
  if (b.nodeId == 1) {
    lastBatchMs = millis();
    if (!duplicate) { lastBatch = b; addToWindow(b); evaluateBatchAlerts(b); }
    if (!sensorConnected) { sensorConnected = true; postEvent("{\"event\":\"sensor_node\",\"state\":\"connected\"}"); }
  }
}
void readSensorLink() {
  while (Serial2.available()) {
    char c = Serial2.read();
    if (c == '\n') {
      linkLine[linkLen] = 0;
      SensorBatch b;
      if (!linkOverflow && linkLen && parseBatch(linkLine,b)) acceptBatch(b,false);
      else if (linkLen || linkOverflow) ++badLines;
      linkLen = 0; linkOverflow = false;
    } else if (c != '\r') {
      if (!linkOverflow && linkLen < sizeof(linkLine)-1) linkLine[linkLen++] = c;
      else linkOverflow = true;
    }
  }
  if (sensorConnected && millis()-lastBatchMs >= SENSOR_TIMEOUT_MS) {
    sensorConnected=false; resetSensorAlerts(); postEvent("{\"event\":\"sensor_node\",\"state\":\"disconnected\"}");
  }
}
void serviceSimNodes() {
  if (!simulateNodes || millis()-lastSimMs < 1000) return;
  lastSimMs=millis(); ++simSeq;
  for (unsigned long id=9; id<=10; ++id) {
    char body[240], frame[250];
    snprintf(body,sizeof(body),"B,%lu,%lu,G,0,0,0,0,0,0,0,0,I,0,0,0,0,0,0,0,0,0,U,%lu,%lu,1,V,0",id,simSeq,id*10,id*10);
    uint8_t sum=0; for(const char *p=body;*p;++p) sum^=(uint8_t)*p;
    snprintf(frame,sizeof(frame),"%s*%02X",body,sum);
    SensorBatch b; if(parseBatch(frame,b)) acceptBatch(b,true);
  }
}

// =====================================================================
// Microphone task (INMP441 -> 16 kHz PCM16 stream for Backend)
// =====================================================================
void micTask(void *) {
  static int32_t raw[256];
  static int16_t pcm[256];
  float prevIn = 0, prevOut = 0;
  for (;;) {
    size_t bytes = mic.readBytes((char *)raw, sizeof(raw));
    size_t n = bytes / sizeof(raw[0]);
    if (n == 0) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }
    double sq = 0;
    for (size_t i = 0; i < n; i++) {
      float x = (float)(raw[i] >> 8);                // 24-bit sample
      float y = x - prevIn + 0.995f * prevOut;       // DC blocker
      prevIn = x;
      prevOut = y;
      sq += (double)y * y;
      float s = y * MIC_GAIN / 256.0f;               // 24-bit -> 16-bit with gain
      pcm[i] = (int16_t)constrain((int32_t)s, -32768, 32767);
    }
    portENTER_CRITICAL(&micMux);
    micSumSq += sq;
    micCount += n;
    portEXIT_CRITICAL(&micMux);

    if (recCapture) {
      size_t len = n * 2;
      if (xStreamBufferSpacesAvailable(recStream) >= len) xStreamBufferSend(recStream, pcm, len, 0);
      else recDroppedBytes += len;
    }
  }
}

void updateMicLevelForSerial() {
  portENTER_CRITICAL(&micMux);
  double sq = micSumSq;
  uint32_t n = micCount;
  micSumSq = 0;
  micCount = 0;
  portEXIT_CRITICAL(&micMux);
  if (n > 0) micRms = sqrt(sq / n);
}

void makeRecordingName(char *out, size_t size) {
  time_t now = time(nullptr);
  if (now > 1700000000) {
    struct tm t;
    localtime_r(&now, &t);
    char stamp[20];
    strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &t);
    snprintf(out, size, "%s_%s.wav", DEVICE_NAME, stamp);
  } else {
    snprintf(out, size, "%s_boot%lu.wav", DEVICE_NAME, (unsigned long)millis());
  }
}

// =====================================================================
// Recorder task: saves /rec/<name>.wav then kicks transferTask
// =====================================================================
void recorderTask(void *) {
  static uint8_t chunk[1024];
  File file;
  char name[NAME_LEN], partPath[64], finalPath[64];
  uint32_t dataBytes = 0, maxBytes = 0;

  for (;;) {
    if (recState == REC_IDLE) {
      if (!recStartReq) { vTaskDelay(pdMS_TO_TICKS(50)); continue; }
      recStartReq = false;
      recStopReq = false;

      size_t freeBytes = fsFreeBytes();
      if (freeBytes < FS_RESERVE_BYTES + REC_BYTES_PER_SEC * 2) {
        reportError("storage_full");
        continue;
      }
      maxBytes = min((size_t)(MAX_RECORD_SECONDS * REC_BYTES_PER_SEC), freeBytes - FS_RESERVE_BYTES);
      maxBytes &= ~1u;

      makeRecordingName(name, sizeof(name));
      snprintf(partPath, sizeof(partPath), "/rec/%s.part", name);
      snprintf(finalPath, sizeof(finalPath), "/rec/%s", name);
      file = LittleFS.open(partPath, "w");
      if (!file) { reportError("cannot_create_file"); continue; }
      uint8_t header[44];
      buildWavHeader(header, 0);
      file.write(header, 44);
      dataBytes = 0;

      while (xStreamBufferReceive(recStream, chunk, sizeof(chunk), 0) > 0) {}
      recDroppedBytes = 0;
      recStartMs = millis();
      setText(currentRecording, sizeof(currentRecording), name);
      recState = REC_RECORDING;
      recCapture = true;
      postEvent("{\"event\":\"recording_started\",\"file\":\"%s\",\"max_seconds\":%lu}",
                name, (unsigned long)(maxBytes / REC_BYTES_PER_SEC));
      continue;
    }

    size_t n = xStreamBufferReceive(recStream, chunk, sizeof(chunk), pdMS_TO_TICKS(100));
    bool writeFailed = false;
    if (n > 0) {
      n = min(n, (size_t)(maxBytes - dataBytes));
      if (file.write(chunk, n) != n) writeFailed = true;
      dataBytes += n;
    }
    bool full = dataBytes >= maxBytes || writeFailed;
    if (!recStopReq && !full) continue;

    recCapture = false;
    recStopReq = false;
    recState = REC_SAVING;
    while (!writeFailed && dataBytes < maxBytes &&
           (n = xStreamBufferReceive(recStream, chunk, sizeof(chunk), pdMS_TO_TICKS(30))) > 0) {
      n = min(n, (size_t)(maxBytes - dataBytes));
      if (file.write(chunk, n) != n) writeFailed = true;
      dataBytes += n;
    }
    uint8_t header[44];
    buildWavHeader(header, dataBytes);
    bool headerOk = file.seek(0) && file.write(header, 44)==44;
    file.close();
    file = File();
    LittleFS.remove(finalPath);
    if (writeFailed || !headerOk || !LittleFS.rename(partPath, finalPath)) {
      setText(currentRecording, sizeof(currentRecording), "");
      reportError("recording_finalize_failed");
      recState=REC_IDLE;
      continue; // Keep partial for recovery; never claim successful save.
    }

    if (recDroppedBytes > 0) Serial.printf("Recorder: %lu bytes dropped (flash busy)\n", (unsigned long)recDroppedBytes);
    setText(currentRecording, sizeof(currentRecording), "");
    postEvent("{\"event\":\"recording_saved\",\"file\":\"%s\",\"seconds\":%.1f,\"reason\":\"%s\"}",
              name, dataBytes / (float)REC_BYTES_PER_SEC,
              writeFailed ? "storage_full" : (dataBytes >= maxBytes ? "max_length" : "stopped"));
    recState = REC_IDLE;
    uploadKick = true;
  }
}

// =====================================================================
// Speaker task: plays WAV files from /snd (or test tone) on MAX98357A
// =====================================================================
int32_t volumeGainQ15() {
  int v = constrain((int)volumePercent, 0, MAX_VOLUME);
  return (int32_t)v * v * 32768 / 10000;
}

void speakerTask(void *) {
  static int16_t inBuf[512];
  static int16_t outBuf[1024];
  char name[NAME_LEN];

  for (;;) {
    if (xQueueReceive(playQueue, name, portMAX_DELAY) != pdTRUE) continue;
    speakerStopReq = false;

    bool tone = strcmp(name, TEST_TONE) == 0;
    WavInfo info = {16000, 1, 16, 0, 16000 * 2};
    File f;
    if (!tone) {
      char path[64];
      soundPath(name, path, sizeof(path));
      f = LittleFS.open(path, "r");
      if (!f) { reportError("sound_not_loaded"); continue; }
      if (!parseWav(f, info)) { f.close(); reportError("bad_wav_format"); continue; }
      f.seek(info.dataOffset);
    }

    speaker.setPins(SPK_BCLK_PIN, SPK_LRC_PIN, SPK_DIN_PIN);
    if (!speaker.begin(I2S_MODE_STD, info.rate, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO)) {
      if (f) f.close();
      reportError("speaker_init_failed");
      continue;
    }
    setText(speakerFile, sizeof(speakerFile), tone ? "test_tone" : name);
    speakerPlaying = true;
    postEvent("{\"event\":\"sound_playing\",\"file\":\"%s\",\"seconds\":%.1f}",
              tone ? "test_tone" : name, info.dataSize / (float)(info.rate * info.channels * 2));

    const char *endReason = "finished";
    uint32_t remaining = info.dataSize;
    uint32_t toneIndex = 0;
    size_t frameBytes = info.channels * 2;
    while (remaining >= frameBytes) {
      if (speakerStopReq) { endReason = "stopped"; break; }
      if (uxQueueMessagesWaiting(playQueue) > 0) { endReason = "replaced"; break; }
      size_t want = min((size_t)remaining, sizeof(inBuf));
      want -= want % frameBytes;
      size_t got;
      if (tone) {
        for (size_t i = 0; i < want / 2; i++, toneIndex++)
          inBuf[i] = (int16_t)(12000 * sinf(2.0f * PI * 440.0f * toneIndex / 16000.0f));
        got = want;
      } else {
        got = f.read((uint8_t *)inBuf, want);
        got -= got % frameBytes;
      }
      if (got == 0) { endReason="read_failed"; break; }
      remaining -= got;

      int32_t gain = volumeGainQ15();
      size_t frames = got / frameBytes;
      for (size_t i = 0; i < frames; i++) {
        int32_t l = inBuf[i * info.channels];
        int32_t r = info.channels == 2 ? inBuf[i * 2 + 1] : l;
        outBuf[i * 2] = (int16_t)((l * gain) >> 15);
        outBuf[i * 2 + 1] = (int16_t)((r * gain) >> 15);
      }
      size_t bytes=speaker.write((uint8_t *)outBuf, frames * 4);
      if(bytes!=frames*4) { endReason="write_failed"; break; }
    }

    memset(outBuf, 0, sizeof(outBuf));
    for (int i = 0; i < 4; i++) speaker.write((uint8_t *)outBuf, sizeof(outBuf));
    speaker.end();
    if (f) f.close();
    speakerPlaying = false;
    setText(speakerFile, sizeof(speakerFile), "");
    postEvent("{\"event\":\"sound_%s\",\"file\":\"%s\"}", endReason, tone ? "test_tone" : name);
  }
}

void stopSpeakerAndWait() {
  xQueueReset(playQueue);
  speakerStopReq = true;
  for (int i = 0; i < 50 && speakerPlaying; i++) vTaskDelay(pdMS_TO_TICKS(10));
}

// =====================================================================
// FastAPI Backend Transfer (POST /audio with x-api-key + play WAV reply)
// =====================================================================
// Paces LittleFS reads in 512 B chunks so ESP32's TCP send buffer doesn't
// overflow and trigger HTTPClient's 1 ms short-write abort over internet TLS.
class PacedFileStream : public Stream {
  File &_f;
public:
  explicit PacedFileStream(File &f) : _f(f) {}
  int available() override { return _f.available(); }
  int read() override { return _f.read(); }
  int peek() override { return _f.peek(); }
  size_t write(uint8_t) override { return 0; }
  size_t readBytes(char *buffer, size_t length) override {
    size_t chunk = min(length, (size_t)512);
    size_t got = _f.read((uint8_t *)buffer, chunk);
    vTaskDelay(pdMS_TO_TICKS(8));
    return got;
  }
};

// Returns true if the recording was handled (success or permanent rejection),
// false only on transient network/5xx errors that should be retried later.
bool sendRecordingToBackend(const char *name) {
  char recPath[64];
  snprintf(recPath, sizeof(recPath), "/rec/%s", name);
  File recFile = LittleFS.open(recPath, "r");
  if (!recFile) return true;
  size_t recSize = recFile.size();

  // E5: fail closed. Never send microphone audio/API key over plaintext.
  if (!backendConfigured() || time(nullptr) < 1700000000) {
    recFile.close(); return false;
  }
  WiFiClientSecure tlsClient;
  tlsClient.setCACert(BACKEND_ROOT_CA);
  tlsClient.setHandshakeTimeout(15);

  HTTPClient http;
  // NOTE: In ESP32 Core 3.x, ssl_client->socket_timeout comes from connectTimeout!
  http.setConnectTimeout(25000);
  http.setTimeout(30000);

  bool begun = http.begin(tlsClient, backend_url);
  if (!begun) {
    recFile.close();
    reportError("backend_begin_failed");
    return false;
  }

  http.addHeader("Content-Type", "audio/wav");
  http.addHeader("x-api-key", backend_pass);

  const char *headerKeys[] = {
    "Content-Type",
    "X-Verified",
    "X-Similarity",
    "X-Sound-Id",
    "X-Speaker-Match",
    "X-Word-Match",
  };
  http.collectHeaders(headerKeys, 6);

  transferState = XFER_SENDING;
  shadowDirty = true;
  Serial.printf("Sending %s (%u bytes, freeHeap=%u) to %s...\n",
                name, (unsigned)recSize, (unsigned)ESP.getFreeHeap(), backend_url);

  PacedFileStream pacedStream(recFile);
  int code = http.sendRequest("POST", &pacedStream, recSize);
  recFile.close();   // Free file handle before possibly saving returned WAV
  Serial.printf("[HTTP TEST] code=%d heap=%u largest=%u\n",code,(unsigned)ESP.getFreeHeap(),(unsigned)ESP.getMaxAllocHeap());

  if (code <= 0 || code >= 500) {
    char tlsErr[96] = "";
    tlsClient.lastError(tlsErr, sizeof(tlsErr));
    Serial.printf("Backend unreachable/server error: HTTP %d (%s) tls='%s' freeHeap=%u\n",
                  code, http.errorToString(code).c_str(), tlsErr, (unsigned)ESP.getFreeHeap());
    http.end();
    transferState = XFER_IDLE;
    char why[64];
    snprintf(why, sizeof(why), "backend_http_%d", code);
    setText(lastError, sizeof(lastError), why);
    postEvent("{\"event\":\"backend_retry\",\"file\":\"%s\",\"http\":%d}", name, code);
    return false;   // Keep file in /rec to retry
  }

  Serial.printf("[AI RESPONSE] HTTP=%d verified=%s speaker_match=%s word_match=%s similarity=%s\n", code,http.header("X-Verified").c_str(),http.header("X-Speaker-Match").c_str(),http.header("X-Word-Match").c_str(),http.header("X-Similarity").c_str());
  String contentType = http.header("Content-Type");
  contentType.toLowerCase();
  String verifiedHdr = http.header("X-Verified");
  verifiedHdr.toLowerCase();

  // ---- CASE 1: audio/wav reply (sent when verification FAILS) => Save & play WAV ----
  if ((code == 200 || code == 403) && contentType.startsWith("audio/wav")) {
    String sim = http.header("X-Similarity");
    String soundId = http.header("X-Sound-Id");
    String spkMatch = http.header("X-Speaker-Match");
    String wordMatch = http.header("X-Word-Match");
    bool isVerified = (verifiedHdr == "true");
    char finalSndPath[64], partSndPath[72];
    soundPath(VERIFIED_SOUND_FILE, finalSndPath, sizeof(finalSndPath));
    snprintf(partSndPath, sizeof(partSndPath), "%s.part", finalSndPath);

    int expectedLen = http.getSize();
    const char *saveFail = nullptr;
    int written = 0;

    if (expectedLen > 0 && (size_t)expectedLen + FS_RESERVE_BYTES > fsFreeBytes()) {
      saveFail = "storage_full_for_reply";
    } else {
      File out = LittleFS.open(partSndPath, "w");
      if (!out) {
        saveFail = "cannot_save_reply_wav";
      } else {
        written = http.writeToStream(&out);
        out.close();
        if (written <= 44 || (expectedLen > 0 && written != expectedLen)) {
          saveFail = "incomplete_reply_wav";
        }
      }
    }
    http.end();
    transferState = XFER_IDLE;
    LittleFS.remove(recPath);
    setText(lastRecording, sizeof(lastRecording), name);

    if (!saveFail) {
      File check = LittleFS.open(partSndPath, "r");
      WavInfo info;
      bool valid = check && parseWav(check, info);
      if (check) check.close();
      if (!valid) saveFail = "bad_reply_wav";
    }

    if (saveFail) {
      LittleFS.remove(partSndPath);
      reportError(saveFail);
      return true;
    }

    char playing[NAME_LEN];
    getText(playing, sizeof(playing), speakerFile);
    if (speakerPlaying && strcmp(playing, VERIFIED_SOUND_FILE) == 0) stopSpeakerAndWait();

    LittleFS.remove(finalSndPath);
    if (!LittleFS.rename(partSndPath, finalSndPath)) {
      reportError("reply_rename_failed"); return true;
    }

    setText(lastError, sizeof(lastError), "");
    if (isVerified) {
      setText(lastBackendResult, sizeof(lastBackendResult), "verified");
      postEvent("{\"event\":\"voice_verified\",\"similarity\":\"%s\",\"sound\":\"%s\",\"bytes\":%d}",
                sim.c_str(), soundId.c_str(), written);
    } else {
      setText(lastBackendResult, sizeof(lastBackendResult), "rejected");
      Serial.printf("Verification failed -> playing sound '%s' (sim=%s, speaker=%s, word=%s)\n",
                    soundId.c_str(), sim.c_str(), spkMatch.c_str(), wordMatch.c_str());
      postEvent("{\"event\":\"voice_rejected\",\"similarity\":\"%s\",\"speaker\":%s,\"word\":%s,\"sound\":\"%s\",\"bytes\":%d}",
                sim.c_str(),
                spkMatch == "true" ? "true" : "false",
                wordMatch == "true" ? "true" : "false",
                soundId.c_str(), written);
    }

    // Immediately play the user-selected sound on MAX98357A speaker!
    char playName[NAME_LEN];
    strlcpy(playName, VERIFIED_SOUND_FILE, sizeof(playName));
    xQueueOverwrite(playQueue, playName);
    return true;
  }

  // Read JSON body for verified success (200), enrollment (200), or error (400/401/403/404)
  String body = http.getString();
  String sim = http.header("X-Similarity");
  String spkMatch = http.header("X-Speaker-Match");
  String wordMatch = http.header("X-Word-Match");
  http.end();
  transferState = XFER_IDLE;

  // Recording was delivered to backend; remove local copy so we don't resend it endlessly
  LittleFS.remove(recPath);
  setText(lastRecording, sizeof(lastRecording), name);

  // ---- CASE 2: HTTP 200 + JSON + X-Verified: true => train=0 VERIFIED (no sound played) ----
  if (code == 200 && verifiedHdr == "true") {
    setText(lastError, sizeof(lastError), "");
    setText(lastBackendResult, sizeof(lastBackendResult), "verified");
    Serial.printf("Voice verified (sim=%s) - no sound played.\n", sim.c_str());
    postEvent("{\"event\":\"voice_verified\",\"similarity\":\"%s\"}", sim.c_str());
    return true;
  }

  // ---- CASE 3: HTTP 200 + JSON => train=1 Enrollment progress/completion ----
  if (code == 200) {
    char clips[12] = "?", target[12] = "?", enrolled[12] = "false";
    jsonValue(body.c_str(), "clips_collected", clips, sizeof(clips));
    jsonValue(body.c_str(), "target_clips", target, sizeof(target));
    jsonValue(body.c_str(), "enrolled", enrolled, sizeof(enrolled));

    bool isDone = strcmp(enrolled, "true") == 0;
    setText(lastError, sizeof(lastError), "");
    setText(lastBackendResult, sizeof(lastBackendResult), isDone ? "enrolled" : "enrolling");
    Serial.printf("Enrollment response: %s\n", body.c_str());
    postEvent("{\"event\":\"voice_enroll\",\"clips\":%s,\"target\":%s,\"enrolled\":%s}",
              clips, target, isDone ? "true" : "false");
    return true;
  }

  // ---- CASE 4: HTTP 403 JSON => train=0 Rejected (if response_format=json) ----
  if (code == 403) {
    setText(lastBackendResult, sizeof(lastBackendResult), "rejected");
    Serial.printf("Verification rejected (sim=%s, speaker=%s, word=%s): %s\n",
                  sim.c_str(), spkMatch.c_str(), wordMatch.c_str(), body.c_str());
    postEvent("{\"event\":\"voice_rejected\",\"similarity\":\"%s\",\"speaker\":%s,\"word\":%s}",
              sim.c_str(),
              spkMatch == "true" ? "true" : "false",
              wordMatch == "true" ? "true" : "false");
    return true;
  }

  // ---- CASE 4: HTTP 401 / 400 / 404 config or state error ----
  Serial.printf("Backend error HTTP %d: %s\n", code, body.c_str());
  char why[64];
  if (code == 401) strlcpy(why, "invalid_x_api_key_401", sizeof(why));
  else snprintf(why, sizeof(why), "backend_http_%d", code);
  setText(lastBackendResult, sizeof(lastBackendResult), "error");
  reportError(why);
  return true;
}

int findPendingRecording(char *first, size_t size) {
  int count = 0;
  first[0] = '\0';
  File dir = LittleFS.open("/rec");
  if (!dir) return 0;
  for (File f = dir.openNextFile(); f; f = dir.openNextFile()) {
    if (!f.isDirectory() && endsWithNoCase(f.name(), ".wav")) {
      if (count == 0) strlcpy(first, f.name(), size);
      count++;
    }
    f.close();
  }
  dir.close();
  return count;
}

void buildBackendAlertUrl(char *out, size_t size) {
  strlcpy(out, backend_url, size);
  size_t len = strlen(out);
  while (len > 0 && out[len - 1] == '/') out[--len] = '\0';
  if (len >= 6 && strcasecmp(out + len - 6, "/audio") == 0) {
    out[len - 6] = '\0';
  }
  strlcat(out, "/alert", size);
}

bool sendDiscordAlertNotification(const AlertNotifyMsg &msg) {
  if (!discordAlertConfigured() || WiFi.status() != WL_CONNECTED || time(nullptr) < 1700000000) {
    return false;
  }

  const char *kindName = (msg.kind >= 0 && msg.kind < ALERT_COUNT) ? ALERT_NAMES[msg.kind] : "test";
  char url[192];
  char body[384];
  bool directDiscord = discordDirectConfigured();

  if (directDiscord) {
    strlcpy(url, DISCORD_WEBHOOK_URL, sizeof(url));
    if (msg.kind == ALERT_GPS) {
      snprintf(body, sizeof(body),
               "{\"content\":\"BAGGUARD Alert [%s] - GPS Geofence: moved %.2f m from home (limit %.1f m) at (%.6f, %.6f).\"}",
               DEVICE_NAME, msg.value, msg.limit, msg.lat, msg.lon);
    } else if (msg.kind == ALERT_ULTRA) {
      snprintf(body, sizeof(body),
               "{\"content\":\"BAGGUARD Alert [%s] - Ultrasonic: distance %.2f cm exceeded limit %.1f cm.\"}",
               DEVICE_NAME, msg.value, msg.limit);
    } else if (msg.kind == ALERT_LIGHT) {
      snprintf(body, sizeof(body),
               "{\"content\":\"BAGGUARD Alert [%s] - Light Sensor: brightness %.1f%% exceeded limit %.1f%%.\"}",
               DEVICE_NAME, msg.value, msg.limit);
    } else if (msg.kind == ALERT_GYRO) {
      snprintf(body, sizeof(body),
               "{\"content\":\"BAGGUARD Alert [%s] - Gyro / Motion: rotation %.1f deg/s exceeded limit %.1f deg/s.\"}",
               DEVICE_NAME, msg.value, msg.limit);
    } else {
      snprintf(body, sizeof(body),
               "{\"content\":\"BAGGUARD [%s]: Discord alert notification test succeeded.\"}",
               DEVICE_NAME);
    }
  } else {
    buildBackendAlertUrl(url, sizeof(url));
    if (msg.kind == ALERT_GPS) {
      snprintf(body, sizeof(body),
               "{\"device\":\"%s\",\"type\":\"%s\",\"value\":%.2f,\"limit\":%.1f,\"lat\":%.6f,\"lon\":%.6f}",
               DEVICE_NAME, kindName, msg.value, msg.limit, msg.lat, msg.lon);
    } else {
      snprintf(body, sizeof(body),
               "{\"device\":\"%s\",\"type\":\"%s\",\"value\":%.2f,\"limit\":%.1f}",
               DEVICE_NAME, kindName, msg.value, msg.limit);
    }
  }

  WiFiClientSecure tlsClient;
  tlsClient.setCACert(BACKEND_ROOT_CA);
  tlsClient.setHandshakeTimeout(10);

  HTTPClient http;
  http.setConnectTimeout(12000);
  http.setTimeout(15000);
  if (!http.begin(tlsClient, url)) {
    Serial.println("[DISCORD] http.begin failed");
    return false;
  }

  http.addHeader("Content-Type", "application/json");
  if (!directDiscord) http.addHeader("x-api-key", backend_pass);

  int code = http.POST((uint8_t *)body, strlen(body));
  http.end();

  if (code >= 200 && code < 300) {
    Serial.printf("[DISCORD] Notification sent (%s via %s, HTTP %d)\n",
                  kindName, directDiscord ? "webhook" : "backend", code);
    postEvent("{\"event\":\"discord_notify\",\"type\":\"%s\",\"ok\":true,\"http\":%d}", kindName, code);
    return true;
  }

  char tlsErr[96] = "";
  if (code <= 0) tlsClient.lastError(tlsErr, sizeof(tlsErr));
  Serial.printf("[DISCORD] Notification failed (%s, HTTP %d, tls='%s')\n", kindName, code, tlsErr);
  postEvent("{\"event\":\"discord_notify\",\"type\":\"%s\",\"ok\":false,\"http\":%d}", kindName, code);
  // Treat 4xx (e.g. missing endpoint or bad webhook) as non-retryable so queue doesn't stall
  return (code >= 400 && code < 500);
}

void transferTask(void *) {
  uint32_t lastScanMs = 0, nextTryMs = 0, nextAlertTryMs = 0;
  int failures = 0;
  bool warned = false;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(200));
    if (!backendConfigured() && !discordDirectConfigured()) {
      if (!warned) {
        Serial.println("Backend URL/password not configured in config.h.");
        warned = true;
      }
      continue;
    }
    if (WiFi.status() != WL_CONNECTED || time(nullptr) < 1700000000) continue;

    uint32_t now = millis();

    // 1. Send any queued Discord condition alert immediately
    if (alertNotifyQueue && uxQueueMessagesWaiting(alertNotifyQueue) > 0 &&
        (int32_t)(now - nextAlertTryMs) >= 0) {
      AlertNotifyMsg alertMsg;
      if (xQueueReceive(alertNotifyQueue, &alertMsg, 0) == pdTRUE) {
        audioTransferBusy = true;
        bool sent = sendDiscordAlertNotification(alertMsg);
        audioTransferBusy = false;
        if (!sent && alertMsg.retries < 2) {
          alertMsg.retries++;
          nextAlertTryMs = millis() + 3000;
          xQueueSendToFront(alertNotifyQueue, &alertMsg, 0);
        }
      }
    }

    if (!backendConfigured()) continue;
    if (!uploadKick && now - lastScanMs < 15000) continue;
    uploadKick = false;
    lastScanMs = now;

    char name[NAME_LEN];
    pendingUploads = findPendingRecording(name, sizeof(name));
    if (pendingUploads == 0 || (int32_t)(now - nextTryMs) < 0) continue;

    audioTransferBusy = true;
    bool handled = sendRecordingToBackend(name);
    audioTransferBusy = false;
    if (handled) {
      failures = 0;
      pendingUploads = max(0, (int)pendingUploads - 1);
      uploadKick = true;
    } else {
      failures++;
      // E4: retain recordings on transient failure; capped retry backoff.
      failures = min(failures, 12);
      nextTryMs = millis() + failures * 5000;
      Serial.printf("[E4] Recording retained: %s; retry in %d s\n", name, failures * 5);
    }
  }
}

// =====================================================================
// Commands (NETPIE @msg/bag/<DEVICE_NAME>/cmd, Shadow, and USB Serial)
// =====================================================================
void rejectCommand(const char *reason) {
  postEvent("{\"event\":\"command_rejected\",\"reason\":\"%s\"}", reason);
}

void listSounds(char *out, size_t size) {
  size_t len = 0;
  out[0] = '\0';
  File dir = LittleFS.open("/snd");
  if (!dir) return;
  for (File f = dir.openNextFile(); f; f = dir.openNextFile()) {
    if (!f.isDirectory() && endsWithNoCase(f.name(), ".wav"))
      appendf(out, size, len, "%s%s", len ? "," : "", f.name());
    f.close();
  }
  dir.close();
}

void handleCommand(const char *text) {
  char cmd[16] = "", action[16] = "", file[64] = "", value[16] = "";
  while (*text == ' ') text++;
  if (text[0] == '{') {
    jsonValue(text, "cmd", cmd, sizeof(cmd));
    jsonValue(text, "action", action, sizeof(action));
    jsonValue(text, "file", file, sizeof(file));
    jsonValue(text, "value", value, sizeof(value));
  } else {
    char a[16] = "", b[64] = "";
    sscanf(text, "%15s %15s %63s", cmd, a, b);
    if (strcasecmp(cmd, "volume") == 0) strlcpy(value, a, sizeof(value));
    else { strlcpy(action, a, sizeof(action)); strlcpy(file, b, sizeof(file)); }
  }

  static char lastCmdId[24] = "";
  char id[24] = "";
  if (text[0] == '{' && jsonValue(text, "id", id, sizeof(id))) {
    if (strcmp(id, lastCmdId) == 0) return;
    strlcpy(lastCmdId, id, sizeof(lastCmdId));
  }
  Serial.printf("Command: cmd=%s action=%s file=%s value=%s\n", cmd, action, file, value);

  if (strcasecmp(cmd, "record") == 0) {
    if (strcasecmp(action, "start") == 0) {
      if (!micReady || !fsReady) return rejectCommand("microphone_or_storage_unavailable");
      if (recState != REC_IDLE || recStartReq) return rejectCommand("already_recording");
      recStartReq = true;
    } else if (strcasecmp(action, "stop") == 0) {
      if (recState != REC_RECORDING) return rejectCommand("not_recording");
      recStopReq = true;
    } else rejectCommand("unknown_action");

  } else if (strcasecmp(cmd, "sound") == 0) {
    if (strcasecmp(action, "stop") == 0) {
      stopSpeakerAndWait();
      return;
    }
    const char *target = file[0] ? file : VERIFIED_SOUND_FILE;
    char name[NAME_LEN];
    if (!cleanSoundName(target, name, sizeof(name))) return rejectCommand("bad_file_name");
    char path[64];
    soundPath(name, path, sizeof(path));
    if (strcasecmp(action, "play") == 0) {
      if (!LittleFS.exists(path)) return rejectCommand("sound_not_loaded");
      xQueueOverwrite(playQueue, name);
    } else if (strcasecmp(action, "delete") == 0) {
      char playing[NAME_LEN];
      getText(playing, sizeof(playing), speakerFile);
      if (speakerPlaying && strcmp(playing, name) == 0) stopSpeakerAndWait();
      if (LittleFS.remove(path)) postEvent("{\"event\":\"sound_deleted\",\"file\":\"%s\"}", name);
      else rejectCommand("sound_not_loaded");
    } else rejectCommand("unknown_action");

  } else if (strcasecmp(cmd, "volume") == 0) {
    if (!value[0]) return rejectCommand("missing_value");
    volumePercent = constrain(atoi(value), 0, MAX_VOLUME);
    postEvent("{\"event\":\"volume\",\"value\":%d}", (int)volumePercent);

  } else if (strcasecmp(cmd, "vibration") == 0 || strcasecmp(cmd, "vibrate") == 0) {
    const char *arg = action[0] ? action : value;
    if (strcasecmp(arg, "on") == 0 || strcasecmp(arg, "start") == 0 || strcmp(arg, "1") == 0 || strcasecmp(arg, "true") == 0) {
      setVibrationMotor(true);
    } else if (strcasecmp(arg, "off") == 0 || strcasecmp(arg, "stop") == 0 || strcmp(arg, "0") == 0 || strcasecmp(arg, "false") == 0) {
      setVibrationMotor(false);
    } else if (strcasecmp(arg, "toggle") == 0) {
      setVibrationMotor(!vibrationMotorOn);
    } else {
      rejectCommand("unknown_action");
    }

  } else if (strcasecmp(cmd, "alert") == 0 || strcasecmp(cmd, "geofence") == 0) {
    // text: "alert off light"  json: {"cmd":"alert","action":"off","value":"light"}  ("geofence ..." = gps only)
    bool geo = strcasecmp(cmd, "geofence") == 0;
    const char *arg = action[0] ? action : value;
    const char *target = geo ? "gps" : (file[0] ? file : (action[0] ? value : ""));
    int k = alertIndex(target);
    if (k < 0) return rejectCommand("unknown_alert");
    if (strcasecmp(arg, "reset") == 0) {
      resetGpsHome();
    } else if (strcasecmp(arg, "on") == 0 || strcmp(arg, "1") == 0 || strcasecmp(arg, "true") == 0 ||
               strcasecmp(arg, "off") == 0 || strcmp(arg, "0") == 0 || strcasecmp(arg, "false") == 0) {
      bool on = strcasecmp(arg, "on") == 0 || strcmp(arg, "1") == 0 || strcasecmp(arg, "true") == 0;
      for (int i = 0; i < ALERT_COUNT; i++) if (k == ALERT_COUNT || k == i) alertEnabled[i] = on;
      shadowDirty = true;
      if (!on) {
        for (int i = 0; i < ALERT_COUNT; i++)
          if (k == ALERT_COUNT || k == i) {
            alertHits[i] = 0;
            if (alertActive[i]) {
              float currentValue = i == ALERT_GPS ? geofenceDistM :
                                   i == ALERT_ULTRA ? lastBatch.distAvg :
                                   i == ALERT_LIGHT ? lightPercent : lastBatch.gyroPeak;
              clearAlert(i, currentValue);
            }
          }
      }
      postEvent("{\"event\":\"alert_config\",\"gps\":%d,\"ultrasonic\":%d,\"light\":%d,\"gyro\":%d}",
                (int)alertEnabled[ALERT_GPS], (int)alertEnabled[ALERT_ULTRA],
                (int)alertEnabled[ALERT_LIGHT], (int)alertEnabled[ALERT_GYRO]);
    } else {
      rejectCommand("unknown_action");
    }

  } else if (strcasecmp(cmd, "discord") == 0) {
    queueDiscordAlert(-1, 0.0f, 0.0f);
    postEvent("{\"event\":\"discord_test_queued\"}");

  } else if (strcasecmp(cmd, "status") == 0) {
    postEvent("{\"event\":\"status\",\"record\":%d,\"playing\":%d,\"vibration\":%d,\"pending_uploads\":%d}",
              (int)recState, (int)speakerPlaying, (int)vibrationMotorOn, (int)pendingUploads);
  } else {
    rejectCommand("unknown_command");
  }
}

void handleShadowCommand(const char *json) {
  static bool seeded = false;
  static char seenId[24] = "";
  char id[24] = "";
  if (!jsonValue(json, "cmd_id", id, sizeof(id))) return;
  if (strcmp(id, seenId) == 0) return;
  strlcpy(seenId, id, sizeof(seenId));
  time_t now = time(nullptr);
  if (now > 1700000000) {
    double ageS = (double)now - atof(id) / 1000.0;
    if (ageS > 120 || ageS < -120) { seeded = true; return; }
  } else if (!seeded) {
    seeded = true;
    return;
  }
  seeded = true;
  char name[16] = "", action[16] = "", file[64] = "", value[16] = "", cmdJson[200];
  jsonValue(json, "cmd_name", name, sizeof(name));
  jsonValue(json, "cmd_action", action, sizeof(action));
  jsonValue(json, "cmd_file", file, sizeof(file));
  jsonValue(json, "cmd_value", value, sizeof(value));
  if (!name[0]) return;
  snprintf(cmdJson, sizeof(cmdJson),
           "{\"id\":\"%s\",\"cmd\":\"%s\",\"action\":\"%s\",\"file\":\"%s\",\"value\":\"%s\"}",
           id, name, action, file, value);
  handleCommand(cmdJson);
}

void mqttCallback(char *topic, uint8_t *payload, unsigned int length) {
  if (strcmp(topic, "@shadow/data/updated") == 0) {
    static char buf[1536];
    if (length >= sizeof(buf)) { Serial.printf("Shadow update too big (%u bytes)\n", length); return; }
    memcpy(buf, payload, length);
    buf[length] = '\0';
    handleShadowCommand(buf);
    return;
  }
  if (strcmp(topic, topicCmd) != 0 || length == 0 || length > 250) return;
  char text[256];
  memcpy(text, payload, length);
  text[length] = '\0';
  handleCommand(text);
}

void printFiles() {
  Serial.printf("Storage: %u KB free of %u KB\n", (unsigned)(fsFreeBytes() / 1024),
                (unsigned)(fsReady ? LittleFS.totalBytes() / 1024 : 0));
  const char *dirs[] = {"/rec", "/snd"};
  for (const char *d : dirs) {
    File dir = LittleFS.open(d);
    if (!dir) continue;
    for (File f = dir.openNextFile(); f; f = dir.openNextFile()) {
      Serial.printf("  %s/%s  %u bytes\n", d, f.name(), (unsigned)f.size());
      f.close();
    }
    dir.close();
  }
}

void printHelp() {
  Serial.println(
    "Serial commands:\n"
    "  h = help      t = test speaker tone   r = record start/stop   v = vibration on/off\n"
    "  g = re-lock GPS home here             d = test Discord alert  l = list files   s = status\n"
    "  sim on | sim off | nodes = explicit simulated node test\n"
    "  alert off light | alert on all | alert reset | discord test\n"
    "  or type: record start | record stop | vibration on | vibration off | sound play verified.wav | volume 60");
}

void handleSerialLine(char *line) {
  if (!strcmp(line,"sim on")) { simulateNodes=true; Serial.println("[SIM] ON ids=9,10"); return; }
  if (!strcmp(line,"sim off")) { simulateNodes=false; Serial.println("[SIM] OFF"); return; }
  if (!strcmp(line,"nodes")) {
    for(unsigned id=1;id<=10;++id) if(nodes[id].seen) Serial.printf("[NODE STATUS] id=%u online=%d unique=%lu duplicate=%lu\n",id,(int)(millis()-nodes[id].seenMs<SENSOR_TIMEOUT_MS),nodes[id].uniqueCount,nodes[id].duplicates);
    return;
  }
  if (strlen(line) == 1) {
    switch (line[0]) {
      case 'h': printHelp(); return;
      case 't': {
        char toneName[NAME_LEN];
        strlcpy(toneName, TEST_TONE, sizeof(toneName));
        xQueueOverwrite(playQueue, toneName);
        return;
      }
      case 'r': handleCommand(recState == REC_IDLE ? "record start" : "record stop"); return;
      case 'v': setVibrationMotor(!vibrationMotorOn); return;
      case 'g': resetGpsHome(); return;
      case 'd': queueDiscordAlert(-1, 0.0f, 0.0f); return;
      case 'l': printFiles(); return;
      case 's': shadowDirty = true; lastShadowMs = 0; return;
    }
  }
  handleCommand(line);
}

void readSerialCommands() {
  while (Serial.available()) {
    char c = Serial.read();
    serialLastByteMs = millis();
    if (c == '\n' || c == '\r') {
      serialLine[serialLen] = '\0';
      if (serialLen > 0) handleSerialLine(serialLine);
      serialLen = 0;
    } else if (serialLen < sizeof(serialLine) - 1) {
      serialLine[serialLen++] = c;
    }
  }
  if (serialLen > 0 && millis() - serialLastByteMs > 300) {
    serialLine[serialLen] = '\0';
    handleSerialLine(serialLine);
    serialLen = 0;
  }
}

// =====================================================================
// Network (Wi-Fi + NETPIE Telemetry)
// =====================================================================
// Resolve NTP names before starting SNTP to avoid a pending SNTP DNS callback
// during Arduino NetworkManager's DNS cache invalidation (issue #13055).
bool ntpStarted = false;
void serviceClock() {
  static uint32_t nextTry = 0;
  static char ntpAddress[16];
  if (ntpStarted || WiFi.status() != WL_CONNECTED || (int32_t)(millis()-nextTry)<0) return;
  nextTry = millis()+15000;
  IPAddress ip;
  if (!WiFi.hostByName("pool.ntp.org", ip) && !WiFi.hostByName("time.google.com", ip)) {
    Serial.println("[CLOCK] DNS failed; retry later"); return;
  }
  strlcpy(ntpAddress, ip.toString().c_str(), sizeof(ntpAddress));
  configTzTime(TIMEZONE, ntpAddress, nullptr, nullptr);
  ntpStarted = true;
  Serial.printf("[CLOCK] SNTP started at %s\n", ntpAddress);
}
void serviceNetwork() {
  if (!wifiConfigured()) return;
  uint32_t now = millis();
  if (WiFi.status() != WL_CONNECTED) {
    if (mqttWasConnected) Serial.println("Wi-Fi lost, reconnecting...");
    mqttWasConnected = false;
    if (now - lastWifiAttemptMs >= 10000) {
      lastWifiAttemptMs = now;
      WiFi.reconnect();
    }
    return;
  }
  if (!netpieConfigured()) return;
#if SMARTBAG_MQTT_TLS
  if (time(nullptr) < 1700000000) return;
#endif
  if (!mqtt.connected()) {
    if (mqttWasConnected) Serial.println("NETPIE disconnected, reconnecting...");
    mqttWasConnected = false;
    if (audioTransferBusy || now - lastMqttAttemptMs < 5000) return;
    lastMqttAttemptMs = now;
    if (mqtt.connect(mqtt_Client, mqtt_username, mqtt_password)) {
      bool subOk = mqtt.subscribe(topicCmd);
      mqtt.subscribe("@shadow/data/updated");
      if (!subOk) Serial.println("NETPIE subscribe FAILED");
      mqttWasConnected = true;
      #if SMARTBAG_MQTT_TLS
      Serial.printf("[NETPIE] CONNECTED verified TLS. Listening on %s\n", topicCmd);
#else
      Serial.printf("[NETPIE] CONNECTED original TCP (not encrypted). Listening on %s\n", topicCmd);
#endif
      postEvent("{\"event\":\"online\"}");
    } else {
      Serial.printf("NETPIE connect failed (state %d)\n", mqtt.state());
    }
    return;
  }
  mqtt.loop();
}

void publishEvents() {
  EventMsg m;
  while (xQueueReceive(eventQueue, &m, 0) == pdTRUE) {
    if (mqtt.connected()) mqtt.publish(topicStatus, m.json);
  }
}

const char *recStateName() {
  return recState == REC_RECORDING ? "recording" : recState == REC_SAVING ? "saving" : "idle";
}

const char *transferStateName() {
  return transferState == XFER_SENDING ? "sending_to_backend" : "idle";
}

// E4: durable bounded FIFO of shadow snapshots. All spool operations run in loop task.
const unsigned SPOOL_MAX = 120;
unsigned long spoolNext = 1;
unsigned spoolCount = 0;
unsigned long spoolIds[SPOOL_MAX];
bool audioBusy() { return recState != REC_IDLE || audioTransferBusy || transferState != XFER_IDLE || speakerPlaying; }
void scanSpool() {
  spoolCount = 0; unsigned long maxId = 0;
  File dir = LittleFS.open("/shadowq");
  if (!dir) return;
  for (File f = dir.openNextFile(); f; f = dir.openNextFile()) {
    const char *name = strrchr(f.name(), '/'); name = name ? name + 1 : f.name();
    unsigned long id = 0; char tail[8] = {};
    if (sscanf(name, "%lu.%7s", &id, tail)==2 && !strcmp(tail,"json")) { if (spoolCount < SPOOL_MAX) spoolIds[spoolCount++]=id; if(id>maxId) maxId=id; }
    f.close();
  }
  dir.close();
  for(unsigned i=1;i<spoolCount;++i) { unsigned long v=spoolIds[i]; unsigned j=i; while(j && spoolIds[j-1]>v) { spoolIds[j]=spoolIds[j-1]; --j; } spoolIds[j]=v; }
  if (maxId >= spoolNext) spoolNext = maxId + 1;
}
bool queueShadow(const char *p) {
  if (recState != REC_IDLE || transferState != XFER_IDLE) { /* keep storage available during audio */ if (fsFreeBytes() < 512UL * 1024) return false; }
  if (!fsReady || spoolCount >= SPOOL_MAX || fsFreeBytes() < 384UL * 1024) { Serial.println("[E4] SPOOL_FULL_OR_UNAVAILABLE: snapshot lost"); return false; }
  unsigned long id=spoolNext++; char path[64]; snprintf(path,sizeof(path),"/shadowq/%010lu.json",id);
  File f=LittleFS.open("/shadowq/pending.tmp","w"); if(!f) return false;
  size_t n=f.print(p); f.close();
  if(n!=strlen(p) || !LittleFS.rename("/shadowq/pending.tmp",path)) { LittleFS.remove("/shadowq/pending.tmp"); return false; }
  spoolIds[spoolCount++]=id; Serial.printf("[E4] BUFFERED pending=%u\n",spoolCount); return true;
}
void drainShadow() {
  static uint32_t last=0;
  if(audioBusy() || !fsReady || WiFi.status()!=WL_CONNECTED || !mqtt.connected() || !spoolCount || millis()-last<1000) return;
  last=millis();
  char path[64]; snprintf(path,sizeof(path),"/shadowq/%010lu.json",spoolIds[0]);
  File f=LittleFS.open(path,"r"); if(!f) { scanSpool(); return; }
  static char payload[4096]; size_t n=f.readBytes(payload,sizeof(payload)-1); bool complete=f.size()==n; f.close(); payload[n]=0;
  if(complete && n && mqtt.publish("@shadow/data/update",payload)) {
    if(LittleFS.remove(path)) { --spoolCount; memmove(spoolIds,spoolIds+1,spoolCount*sizeof(spoolIds[0])); Serial.printf("[E4] REPLAY pending=%u\n",spoolCount); }
  }
}


// Publishes Pin 19 sensor values + local Light sensor + status to NETPIE (no mic audio sent to NETPIE)
void publishShadow() {
  updateMicLevelForSerial();
  static char p[4096];
  size_t n = 0;
  char err[64], lastRec[NAME_LEN], lastRes[32], spk[NAME_LEN], sounds[256];
  getText(err, sizeof(err), lastError);
  getText(lastRec, sizeof(lastRec), lastRecording);
  getText(lastRes, sizeof(lastRes), lastBackendResult);
  getText(spk, sizeof(spk), speakerFile);
  listSounds(sounds, sizeof(sounds));

  appendf(p, sizeof(p), n, "{\"data\":{");
  appendf(p, sizeof(p), n, "\"sample_epoch\":%lu,", (unsigned long)(time(nullptr) >= 1700000000 ? time(nullptr) : 0));
  appendf(p, sizeof(p), n, "\"uptime_s\":%lu,\"wifi_rssi\":%d,", (unsigned long)(millis() / 1000), (int)WiFi.RSSI());
  appendf(p, sizeof(p), n, "\"sensor_connected\":%s,", sensorConnected ? "true" : "false");
  if (sensorConnected && winBatches > 0) {
    const SensorBatch &b = lastBatch;
    appendf(p, sizeof(p), n,
            "\"gps_connected\":%s,\"gps_fix\":%s,\"gps_lat\":%.6f,\"gps_lon\":%.6f,"
            "\"gps_alt_m\":%.1f,\"gps_speed_kmh\":%.1f,\"gps_sats\":%d,\"gps_sats_view\":%d,",
            b.gpsConnected ? "true" : "false", b.gpsFix ? "true" : "false", b.lat, b.lon,
            b.altM, b.speedKmh, b.satsUsed, b.satsView);
    float k = winImu ? 1.0f / winImu : 0;
    appendf(p, sizeof(p), n,
            "\"imu_ok\":%s,\"accel_x\":%.3f,\"accel_y\":%.3f,\"accel_z\":%.3f,"
            "\"gyro_x\":%.2f,\"gyro_y\":%.2f,\"gyro_z\":%.2f,\"accel_peak_g\":%.3f,\"gyro_peak_dps\":%.1f,",
            winImu ? "true" : "false", winAx * k, winAy * k, winAz * k, winGx * k, winGy * k, winGz * k,
            winAccelPeak, winGyroPeak);
    appendf(p, sizeof(p), n, "\"distance_min_cm\":%.1f,\"distance_avg_cm\":%.1f,\"vibration_count\":%lu,",
            winDistMin, winDist ? winDistAvgSum / winDist : -1.0f, winVibration);
  }
  appendf(p, sizeof(p), n, "\"light_raw\":%d,\"light_percent\":%.1f,\"vibration_motor\":\"%s\",",
          lightRaw, lightPercent, vibrationMotorOn ? "on" : "off");
  appendf(p, sizeof(p), n,
          "\"geofence_locked\":%s,\"home_lat\":%.6f,\"home_lon\":%.6f,\"geofence_distance_m\":%.2f,"
          "\"alert_gps\":%s,\"alert_ultrasonic\":%s,\"alert_light\":%s,\"alert_gyro\":%s,",
          homeLocked ? "true" : "false", homeLat, homeLon, geofenceDistM,
          alertActive[ALERT_GPS] ? "true" : "false", alertActive[ALERT_ULTRA] ? "true" : "false",
          alertActive[ALERT_LIGHT] ? "true" : "false", alertActive[ALERT_GYRO] ? "true" : "false");
  bool allAlertsOn = alertEnabled[ALERT_GPS] && alertEnabled[ALERT_ULTRA] &&
                     alertEnabled[ALERT_LIGHT] && alertEnabled[ALERT_GYRO];
  appendf(p, sizeof(p), n,
          "\"alerts_all_enabled\":%s,\"alert_enabled_gps\":%s,\"alert_enabled_ultrasonic\":%s,\"alert_enabled_light\":%s,\"alert_enabled_gyro\":%s,",
          allAlertsOn ? "true" : "false",
          alertEnabled[ALERT_GPS] ? "true" : "false", alertEnabled[ALERT_ULTRA] ? "true" : "false",
          alertEnabled[ALERT_LIGHT] ? "true" : "false", alertEnabled[ALERT_GYRO] ? "true" : "false");
  appendf(p, sizeof(p), n,
          "\"record_state\":\"%s\",\"record_seconds\":%lu,\"last_recording\":\"%s\","
          "\"last_backend_result\":\"%s\",\"pending_uploads\":%d,",
          recStateName(), recState == REC_RECORDING ? (unsigned long)((millis() - recStartMs) / 1000) : 0UL,
          lastRec, lastRes, (int)pendingUploads);
  appendf(p, sizeof(p), n, "\"speaker_state\":\"%s\",\"speaker_file\":\"%s\",\"volume\":%d,\"sounds\":\"%s\",",
          speakerPlaying ? "playing" : "idle", spk, (int)volumePercent, sounds);
  appendf(p, sizeof(p), n, "\"transfer_state\":\"%s\",\"storage_free_kb\":%u,\"last_error\":\"%s\"",
          transferStateName(), (unsigned)(fsFreeBytes() / 1024), err);
  // Flat fields work with NETPIE dashboard widgets; distinct IDs never mix.
  for(unsigned id=1;id<=10;++id) if(nodes[id].seen) {
    const NodeState &st=nodes[id];
    appendf(p,sizeof(p),n,",\"node_%u_connected\":%s,\"node_%u_seq\":%lu,\"node_%u_distance_cm\":%.1f,\"node_%u_samples\":%lu,\"node_%u_simulated\":%s",id,millis()-st.seenMs<SENSOR_TIMEOUT_MS?"true":"false",id,st.latest.seq,id,st.latest.distAvg,id,st.uniqueCount,id,id>=9?"true":"false");
  }
  appendf(p, sizeof(p), n, "}}");

  if (n >= sizeof(p)-1) { Serial.println("[NETPIE] shadow overflow; not sent"); resetWindow(); return; }
  if (spoolCount || WiFi.status() != WL_CONNECTED || !mqtt.connected() || !mqtt.publish("@shadow/data/update", p)) {
    if (!queueShadow(p)) Serial.println("[E4] Snapshot not stored");
  } else Serial.printf("[NETPIE] SHADOW_SENT bytes=%u (QoS0; verify cloud receipt)\n",(unsigned)n);

  float micDbfs = micRms > 0 ? 20.0f * log10f(micRms / 8388608.0f) : -120.0f;
  Serial.printf("[UPTIME] seconds=%lu\n",(unsigned long)(millis()/1000));
  Serial.println("\n================ GATEWAY ================");
  Serial.printf("Wi-Fi: %s | NETPIE: %s | Backend: %s\n",
                !wifiConfigured() ? "not set" : WiFi.status() == WL_CONNECTED ? "ok" : "connecting",
                !netpieConfigured() ? "not set" : mqtt.connected() ? "ok" : "connecting",
                backendConfigured() ? backend_url : "not set");
  if (sensorConnected && winBatches > 0) {
    Serial.printf("Sensor node (Pin 19): ok (%lu batches, %lu bad lines)\n", (unsigned long)winBatches, badLines);
    float k = winImu ? 1.0f / winImu : 0;
    Serial.printf("  GPS   : %s %s  %.6f, %.6f  sats %d/%d\n",
                  lastBatch.gpsConnected ? "ok" : "no data", lastBatch.gpsFix ? "FIX" : "no fix",
                  lastBatch.lat, lastBatch.lon, lastBatch.satsUsed, lastBatch.satsView);
    if (winImu)
      Serial.printf("  IMU   : accel %.2f %.2f %.2f g | gyro %.1f %.1f %.1f deg/s\n",
                    winAx * k, winAy * k, winAz * k, winGx * k, winGy * k, winGz * k);
    if (winDist)
      Serial.printf("  Ultra : min %.1f cm, avg %.1f cm\n", winDistMin, winDistAvgSum / winDist);
    Serial.printf("  Shake : %lu\n", winVibration);
  } else {
    Serial.println("Sensor node (Pin 19): NOT connected");
  }
  Serial.printf("Light: %d (%.0f%%) | Vibrate (Pin %d): %s | Local Mic Check: %.0f RMS (%.1f dBFS)\n",
                lightRaw, lightPercent, VIBRATION_PIN, vibrationMotorOn ? "ON" : "OFF", micRms, micDbfs);
  Serial.printf("Alerts: GPS %.1f/%.0f m %s | Ultra >%.0f cm %s | Light >%.0f%% %s | Gyro >%.0f dps %s  (!! = hit)\n",
                geofenceDistM, GEOFENCE_RADIUS_M, !alertEnabled[ALERT_GPS] ? "off" : alertActive[ALERT_GPS] ? "!!" : homeLocked ? "ok" : "no home",
                ULTRA_MAX_CM, !alertEnabled[ALERT_ULTRA] ? "off" : alertActive[ALERT_ULTRA] ? "!!" : "ok",
                LIGHT_MAX_PERCENT, !alertEnabled[ALERT_LIGHT] ? "off" : alertActive[ALERT_LIGHT] ? "!!" : "ok",
                GYRO_MAX_DPS, !alertEnabled[ALERT_GYRO] ? "off" : alertActive[ALERT_GYRO] ? "!!" : "ok");
  Serial.printf("Record: %s | Backend result: %s | Speaker: %s (vol %d) | Pending: %d | Free: %u KB\n",
                recStateName(), lastRes, speakerPlaying ? "playing" : "idle",
                (int)volumePercent, (int)pendingUploads, (unsigned)(fsFreeBytes() / 1024));
  if (err[0]) Serial.printf("Last error: %s\n", err);

  resetWindow();
}

// =====================================================================
// Storage recovery
// =====================================================================
void recoverStorage() {
  LittleFS.mkdir("/rec");
  LittleFS.mkdir("/snd");
  const char *dirs[] = {"/rec", "/snd"};
  for (const char *d : dirs) {
    File dir = LittleFS.open(d);
    if (!dir) continue;
    char names[16][NAME_LEN + 8];
    size_t sizes[16];
    int count = 0;
    for (File f = dir.openNextFile(); f && count < 16; f = dir.openNextFile()) {
      if (endsWithNoCase(f.name(), ".part")) {
        strlcpy(names[count], f.name(), sizeof(names[count]));
        sizes[count++] = f.size();
      }
      f.close();
    }
    dir.close();
    for (int i = 0; i < count; i++) {
      char path[80], fixed[80];
      snprintf(path, sizeof(path), "%s/%s", d, names[i]);
      if (strcmp(d, "/rec") == 0 && sizes[i] > 44 + REC_BYTES_PER_SEC / 2) {
        File f = LittleFS.open(path, "r+");
        if (f) {
          uint8_t header[44];
          uint32_t data = (sizes[i] - 44) & ~1u;
          buildWavHeader(header, data);
          f.seek(0);
          f.write(header, 44);
          f.close();
          strlcpy(fixed, path, sizeof(fixed));
          fixed[strlen(fixed) - 5] = '\0';
          LittleFS.rename(path, fixed);
          Serial.printf("Recovered unfinished recording %s\n", fixed);
          continue;
        }
      }
      LittleFS.remove(path);
    }
  }
}

// =====================================================================
void setup() {
  pinMode(VIBRATION_PIN, OUTPUT);
  digitalWrite(VIBRATION_PIN, LOW);

  Serial.begin(115200);
  Serial2.setRxBufferSize(2048);
  Serial2.begin(115200, SERIAL_8N1, LINK_RX_PIN, LINK_TX_PIN);
  analogReadResolution(12);
  delay(300);
  Serial.println("\n=== Gateway Node Starting ===");

  eventQueue = xQueueCreate(16, sizeof(EventMsg));
  playQueue = xQueueCreate(1, NAME_LEN);
  alertNotifyQueue = xQueueCreate(8, sizeof(AlertNotifyMsg));
  recStream = xStreamBufferCreate(8 * 1024, 1);

  snprintf(topicCmd, sizeof(topicCmd), "@msg/bag/%s/cmd", DEVICE_NAME);
  snprintf(topicStatus, sizeof(topicStatus), "@msg/bag/%s/status", DEVICE_NAME);

  // Storage
  fsReady = LittleFS.begin(false); // Do not erase buffered data on mount failure.
  if (fsReady) {
    recoverStorage();
    LittleFS.mkdir("/shadowq");
    LittleFS.remove("/shadowq/pending.tmp");
    scanSpool();
    Serial.printf("Storage: %u KB total, %u KB free\n",
                  (unsigned)(LittleFS.totalBytes() / 1024), (unsigned)(fsFreeBytes() / 1024));
    if (LittleFS.totalBytes() < 1800UL * 1024)
      Serial.println("WARNING: small storage. Select Partition Scheme 'No OTA (2MB APP/2MB SPIFFS)'.");
  } else {
    Serial.println("ERROR: LittleFS mount failed - recording and speaker playback disabled.");
  }

  // Microphone (I2S0)
  mic.setPins(MIC_SCK_PIN, MIC_WS_PIN, -1, MIC_SD_PIN);
  mic.setTimeout(50);
  micReady = mic.begin(I2S_MODE_STD, MIC_SAMPLE_RATE, I2S_DATA_BIT_WIDTH_32BIT,
                       I2S_SLOT_MODE_MONO, I2S_STD_SLOT_LEFT);
  Serial.println(micReady ? "Microphone: ready" : "Microphone: FAILED to start");

  if (micReady) xTaskCreatePinnedToCore(micTask, "mic", 4096, nullptr, 3, nullptr, 1);
  xTaskCreatePinnedToCore(recorderTask, "recorder", 4096, nullptr, 2, nullptr, 1);
  xTaskCreatePinnedToCore(speakerTask, "speaker", 4096, nullptr, 2, nullptr, 1);
  xTaskCreatePinnedToCore(transferTask, "transfer", 10240, nullptr, 1, nullptr, 0);

  // Network
  if (wifiConfigured()) {
    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid, password);
    WiFi.setTxPower(WIFI_LOW_POWER ? WIFI_POWER_8_5dBm : WIFI_POWER_15dBm);
    lastWifiAttemptMs = millis();
    Serial.printf("Wi-Fi: connecting to %s\n", ssid);
  } else {
    Serial.println("Wi-Fi: not configured in config.h");
  }
#if SMARTBAG_MQTT_TLS
  mqttNet.setCACert(NETPIE_ROOT_CA);
  mqttNet.setHandshakeTimeout(5);
#endif
  mqttNet.setConnectionTimeout(3000);
  mqtt.setServer(mqtt_server, mqtt_port);
  Serial.printf("[NETPIE] host=%s port=%d TLS=%d\n", mqtt_server, mqtt_port, SMARTBAG_MQTT_TLS);
  mqtt.setCallback(mqttCallback);
  if (!mqtt.setBufferSize(4608)) Serial.println("[ERROR] MQTT buffer allocation failed");
  mqtt.setKeepAlive(30);
  mqtt.setSocketTimeout(5);

  readLight();
  printHelp();
  lastShadowMs = millis();
}

void loop() {
  readSensorLink();
  serviceClock();
  serviceNetwork();
  readSensorLink();
  drainShadow();
  readSerialCommands();
  serviceSimNodes();
  if(vibrationMotorOn && millis()-motorOnMs>=2000) setVibrationMotor(false);

  uint32_t now = millis();
  if (now - lastLightMs >= 1000) {
    lastLightMs = now;
    readLight();
    evaluateAlert(ALERT_LIGHT, lightPercent > LIGHT_MAX_PERCENT, lightPercent);
  }

  publishEvents();

  bool due = now - lastShadowMs >= SHADOW_INTERVAL_MS;
  bool early = shadowDirty && now - lastShadowMs >= 1000 && spoolCount == 0;
  if ((due || early) && !audioBusy()) {
    shadowDirty = false;
    lastShadowMs = now;
    publishShadow();
  }
  delay(2);
}
