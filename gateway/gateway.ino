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
    - Vibration Motor         IN=GPIO12 (HIGH=ON, LOW=OFF)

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
    {"cmd":"status"}                            status

  Serial Monitor shortcuts:
    h = help   t = test speaker tone   r = record start/stop   v = vibration on/off
    l = list files   s = print/publish status now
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

// ===================== PINS =====================
const int LINK_RX_PIN = 19;               // <- Other ESP32 TX connected to GPIO19
const int LINK_TX_PIN = 21;               // Unused TX pin (must NOT be -1, or Core falls back to GPIO17 = SPK_LRC!)

const int MIC_SCK_PIN = 26;
const int MIC_WS_PIN = 25;
const int MIC_SD_PIN = 27;

const int SPK_BCLK_PIN = 16;
const int SPK_LRC_PIN = 17;
const int SPK_DIN_PIN = 4;

const int LIGHT_PIN = 34;
const int VIBRATION_PIN = 12;             // Vibration motor output (HIGH = ON, LOW = OFF)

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
WiFiClient mqttNet;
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
volatile bool uploadKick = true;
volatile int pendingUploads = 0;

// ===================== OTHER ESP32 SENSOR DATA (PIN 19) =====================
struct SensorBatch {
  unsigned long seq;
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
char linkLine[320];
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
char serialLine[96];
size_t serialLen = 0;
uint32_t serialLastByteMs = 0;

// =====================================================================
// Small helpers
// =====================================================================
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
  return (strncmp(backend_url, "https://", 8) == 0 || strncmp(backend_url, "http://", 7) == 0) &&
         isSet(backend_pass);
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
  digitalWrite(VIBRATION_PIN, on ? HIGH : LOW);
  Serial.printf("Vibration motor (GPIO %d): %s\n", VIBRATION_PIN, on ? "ON" : "OFF");
  postEvent("{\"event\":\"vibration_motor\",\"state\":\"%s\"}", on ? "on" : "off");
}

// =====================================================================
// Other ESP32 Link on Pin 19 (supports v2 'B,...*XX' batch & legacy 'S,...')
// =====================================================================
bool parseBatch(char *line, SensorBatch &b) {
  memset(&b, 0, sizeof(b));
  if (line[0] == 'B') {
    char *star = strrchr(line, '*');
    if (!star) return false;
    uint8_t sum = 0;
    for (char *p = line; p < star; p++) sum ^= (uint8_t)*p;
    if (sum != (uint8_t)strtoul(star + 1, nullptr, 16)) return false;
    *star = '\0';
    int got = sscanf(line,
                     "B,%lu,G,%d,%d,%lf,%lf,%f,%f,%d,%d,I,%d,%f,%f,%f,%f,%f,%f,%f,%f,U,%f,%f,%d,V,%lu",
                     &b.seq, &b.gpsConnected, &b.gpsFix, &b.lat, &b.lon, &b.altM, &b.speedKmh,
                     &b.satsUsed, &b.satsView, &b.imuOk, &b.ax, &b.ay, &b.az, &b.gx, &b.gy, &b.gz,
                     &b.accelPeak, &b.gyroPeak, &b.distMin, &b.distAvg, &b.distHits, &b.vibration);
    return got == 22;
  }
  // Fallback for simpler 'S,<light>,<vibration>,<distance>' or 'S,<vibration>,<distance>'
  if (line[0] == 'S' && line[1] == ',') {
    int ignoredLight = 0;
    unsigned long vib = 0;
    float dist = -1.0f;
    if (sscanf(line, "S,%d,%lu,%f", &ignoredLight, &vib, &dist) == 3 ||
        sscanf(line, "S,%lu,%f", &vib, &dist) == 2) {
      b.vibration = vib;
      b.distMin = dist;
      b.distAvg = dist;
      b.distHits = dist >= 0.0f ? 1 : 0;
      return true;
    }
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

void readSensorLink() {
  while (Serial2.available()) {
    char c = Serial2.read();
    if (c == '\n') {
      linkLine[linkLen] = '\0';
      SensorBatch b;
      if (linkLen > 0 && parseBatch(linkLine, b)) {
        lastBatch = b;
        lastBatchMs = millis();
        addToWindow(b);
        if (!sensorConnected) {
          sensorConnected = true;
          postEvent("{\"event\":\"sensor_node\",\"state\":\"connected\"}");
        }
      } else if (linkLen > 0) {
        badLines++;
      }
      linkLen = 0;
    } else if (c != '\r') {
      if (linkLen < sizeof(linkLine) - 1) linkLine[linkLen++] = c;
      else linkLen = 0;
    }
  }

  if (sensorConnected && millis() - lastBatchMs >= SENSOR_TIMEOUT_MS) {
    sensorConnected = false;
    postEvent("{\"event\":\"sensor_node\",\"state\":\"disconnected\"}");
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
    file.seek(0);
    file.write(header, 44);
    file.close();
    LittleFS.remove(finalPath);
    LittleFS.rename(partPath, finalPath);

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
      if (got == 0) break;
      remaining -= got;

      int32_t gain = volumeGainQ15();
      size_t frames = got / frameBytes;
      for (size_t i = 0; i < frames; i++) {
        int32_t l = inBuf[i * info.channels];
        int32_t r = info.channels == 2 ? inBuf[i * 2 + 1] : l;
        outBuf[i * 2] = (int16_t)((l * gain) >> 15);
        outBuf[i * 2 + 1] = (int16_t)((r * gain) >> 15);
      }
      speaker.write((uint8_t *)outBuf, frames * 4);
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
// Paces LittleFS reads in 1 KB chunks so ESP32's TCP send buffer doesn't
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

  bool useTls = strncmp(backend_url, "https://", 8) == 0;
  WiFiClientSecure tlsClient;
  WiFiClient plainClient;
  if (useTls) {
    tlsClient.setInsecure();
    tlsClient.setHandshakeTimeout(15);
  }

  HTTPClient http;
  // NOTE: In ESP32 Core 3.x, ssl_client->socket_timeout comes from connectTimeout!
  http.setConnectTimeout(25000);
  http.setTimeout(30000);

  bool begun = useTls ? http.begin(tlsClient, backend_url) : http.begin(plainClient, backend_url);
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

  if (code <= 0 || code >= 500) {
    char tlsErr[96] = "";
    if (useTls) tlsClient.lastError(tlsErr, sizeof(tlsErr));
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
    LittleFS.rename(partSndPath, finalSndPath);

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

void transferTask(void *) {
  uint32_t lastScanMs = 0, nextTryMs = 0;
  int failures = 0;
  bool warned = false;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(200));
    if (!backendConfigured()) {
      if (!warned) {
        Serial.println("Backend URL/password not configured in config.h.");
        warned = true;
      }
      continue;
    }
    if (WiFi.status() != WL_CONNECTED) continue;

    uint32_t now = millis();
    if (!uploadKick && now - lastScanMs < 15000) continue;
    uploadKick = false;
    lastScanMs = now;

    char name[NAME_LEN];
    pendingUploads = findPendingRecording(name, sizeof(name));
    if (pendingUploads == 0 || (int32_t)(now - nextTryMs) < 0) continue;

    if (sendRecordingToBackend(name)) {
      failures = 0;
      pendingUploads = max(0, (int)pendingUploads - 1);
      uploadKick = true;
    } else {
      failures++;
      if (failures >= 3) {
        char stuckPath[64];
        snprintf(stuckPath, sizeof(stuckPath), "/rec/%s", name);
        LittleFS.remove(stuckPath);
        Serial.printf("Dropped %s after %d failed upload attempts so queue won't block.\n", name, failures);
        failures = 0;
        uploadKick = true;
      } else {
        nextTryMs = now + failures * 5000;
      }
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
    "  l = list files                        s = print/publish status\n"
    "  or type: record start | record stop | vibration on | vibration off | sound play verified.wav | volume 60");
}

void handleSerialLine(char *line) {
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
  if (!mqtt.connected()) {
    if (mqttWasConnected) Serial.println("NETPIE disconnected, reconnecting...");
    mqttWasConnected = false;
    if (now - lastMqttAttemptMs < 5000) return;
    lastMqttAttemptMs = now;
    if (mqtt.connect(mqtt_Client, mqtt_username, mqtt_password)) {
      bool subOk = mqtt.subscribe(topicCmd);
      mqtt.subscribe("@shadow/data/updated");
      if (!subOk) Serial.println("NETPIE subscribe FAILED");
      mqttWasConnected = true;
      Serial.printf("NETPIE connected. Listening on %s\n", topicCmd);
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

// Publishes Pin 19 sensor values + local Light sensor + status to NETPIE (no mic audio sent to NETPIE)
void publishShadow() {
  updateMicLevelForSerial();
  static char p[1400];
  size_t n = 0;
  char err[64], lastRec[NAME_LEN], lastRes[32], spk[NAME_LEN], sounds[256];
  getText(err, sizeof(err), lastError);
  getText(lastRec, sizeof(lastRec), lastRecording);
  getText(lastRes, sizeof(lastRes), lastBackendResult);
  getText(spk, sizeof(spk), speakerFile);
  listSounds(sounds, sizeof(sounds));

  appendf(p, sizeof(p), n, "{\"data\":{");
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
          "\"record_state\":\"%s\",\"record_seconds\":%lu,\"last_recording\":\"%s\","
          "\"last_backend_result\":\"%s\",\"pending_uploads\":%d,",
          recStateName(), recState == REC_RECORDING ? (unsigned long)((millis() - recStartMs) / 1000) : 0UL,
          lastRec, lastRes, (int)pendingUploads);
  appendf(p, sizeof(p), n, "\"speaker_state\":\"%s\",\"speaker_file\":\"%s\",\"volume\":%d,\"sounds\":\"%s\",",
          speakerPlaying ? "playing" : "idle", spk, (int)volumePercent, sounds);
  appendf(p, sizeof(p), n, "\"transfer_state\":\"%s\",\"storage_free_kb\":%u,\"last_error\":\"%s\"",
          transferStateName(), (unsigned)(fsFreeBytes() / 1024), err);
  appendf(p, sizeof(p), n, "}}");

  if (mqtt.connected()) {
    if (!mqtt.publish("@shadow/data/update", p)) Serial.println("Shadow publish failed (too big?)");
  }

  float micDbfs = micRms > 0 ? 20.0f * log10f(micRms / 8388608.0f) : -120.0f;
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
  Serial.printf("Light: %d (%.0f%%) | Vibrate (Pin 12): %s | Local Mic Check: %.0f RMS (%.1f dBFS)\n",
                lightRaw, lightPercent, vibrationMotorOn ? "ON" : "OFF", micRms, micDbfs);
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
  Serial2.setRxBufferSize(512);
  Serial2.begin(115200, SERIAL_8N1, LINK_RX_PIN, LINK_TX_PIN);
  analogReadResolution(12);
  delay(300);
  Serial.println("\n=== Gateway Node Starting ===");

  eventQueue = xQueueCreate(16, sizeof(EventMsg));
  playQueue = xQueueCreate(1, NAME_LEN);
  recStream = xStreamBufferCreate(8 * 1024, 1);

  snprintf(topicCmd, sizeof(topicCmd), "@msg/bag/%s/cmd", DEVICE_NAME);
  snprintf(topicStatus, sizeof(topicStatus), "@msg/bag/%s/status", DEVICE_NAME);

  // Storage
  fsReady = LittleFS.begin(true);
  if (fsReady) {
    recoverStorage();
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
    configTzTime(TIMEZONE, "pool.ntp.org", "time.google.com");
    Serial.printf("Wi-Fi: connecting to %s\n", ssid);
  } else {
    Serial.println("Wi-Fi: not configured in config.h");
  }
  mqttNet.setConnectionTimeout(3000);
  mqtt.setServer(mqtt_server, mqtt_port);
  mqtt.setCallback(mqttCallback);
  mqtt.setBufferSize(1536);
  mqtt.setKeepAlive(30);
  mqtt.setSocketTimeout(5);

  readLight();
  printHelp();
  lastShadowMs = millis();
}

void loop() {
  serviceNetwork();
  readSensorLink();
  readSerialCommands();

  uint32_t now = millis();
  if (now - lastLightMs >= 1000) {
    lastLightMs = now;
    readLight();
  }

  publishEvents();

  bool due = now - lastShadowMs >= SHADOW_INTERVAL_MS;
  bool early = shadowDirty && now - lastShadowMs >= 1000;
  if (due || early) {
    shadowDirty = false;
    lastShadowMs = now;
    publishShadow();
  }
  delay(2);
}
