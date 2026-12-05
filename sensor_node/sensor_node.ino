/*
  ===================== SENSOR NODE (v2) =====================
  Board : ESP32 DevKit V1  (Tools > Board > "ESP32 Dev Module")
  Needs : no extra libraries, no Wi-Fi, no settings to fill in.

  Sensors on this node
    - GPS      GY-GPS6MV2 (NEO-6M)   UART1  RX=GPIO27  TX=GPIO26
    - IMU      MPU-6050 (GY-521)     I2C    SDA=GPIO17 SCL=GPIO16  (pins labelled TX2 / RX2)
    - Distance HC-SR04               TRIG=GPIO32  ECHO=GPIO33 (through divider!)
    - Shake    KY-002                S=GPIO23

  What it does
    Reads every sensor continuously, and once per second sends ONE grouped
    "batch" line to the gateway over a wire (GPIO19 -> gateway GPIO19):

      B,<seq>,G,<gps...>,I,<imu...>,U,<ultrasonic...>,V,<vibration>*<checksum>\n

      G = GPS        : connected,fix,lat,lon,alt_m,speed_kmh,sats_used,sats_in_view
      I = IMU        : ok,ax,ay,az (g, 1 s average),gx,gy,gz (deg/s, 1 s average),
                       accel_peak_g,gyro_peak_dps (largest value seen in that second)
      U = Ultrasonic : min_cm,avg_cm,valid_echoes   (-1 = no echo this second)
      V = Vibration  : number of shakes counted this second

    The checksum is the XOR of every character between 'B' and '*', written
    as 2 hex digits (same idea as GPS NMEA), so the gateway can drop
    corrupted lines.

  Keep the board still for ~1 second after power-on: the gyro calibrates.
*/

#include <Wire.h>
#include <math.h>

// ===================== PINS =====================
const int LINK_TX_PIN = 19;      // -> gateway GPIO19 (RX)
const int LINK_RX_PIN = 21;      // not used (gateway never talks back)

const int GPS_RX_PIN = 27;       // <- GPS "TX"
const int GPS_TX_PIN = 26;       // -> GPS "RX"
const uint32_t GPS_BAUD = 9600;

const int IMU_SDA_PIN = 17;      // pin labelled TX2 (free: this board uses Serial2 on GPIO19/21)
const int IMU_SCL_PIN = 16;      // pin labelled RX2
const uint8_t IMU_ADDRESS = 0x68;

const int ULTRA_TRIG_PIN = 32;
const int ULTRA_ECHO_PIN = 33;   // HC-SR04 echo is 5 V -> MUST go through the divider

const int VIBRATION_PIN = 23;    // KY-002 "S" (module has its own pull-up)

// ===================== TIMING =====================
const uint32_t BATCH_INTERVAL_MS = 1000;   // one batch per second
const uint32_t IMU_INTERVAL_MS = 20;       // 50 readings per second
const uint32_t ULTRA_INTERVAL_MS = 100;    // 10 pings per second
const uint32_t GPS_TIMEOUT_MS = 3000;      // no valid sentence for 3 s = GPS lost
const uint32_t IMU_RETRY_MS = 5000;

// ===================== GPS STATE =====================
char gpsLine[128];
int gpsLineLen = 0;
uint32_t gpsLastValidMs = 0;
bool gpsFix = false;
double gpsLat = 0, gpsLon = 0;
float gpsAltM = 0, gpsSpeedKmh = 0;
int gpsSatsUsed = 0, gpsSatsView = 0;

// ===================== IMU STATE =====================
bool imuReady = false;
uint32_t imuLastRetryMs = 0;
uint32_t imuLastReadMs = 0;
float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;
// per-batch accumulators
uint32_t imuSamples = 0;
float sumAx = 0, sumAy = 0, sumAz = 0, sumGx = 0, sumGy = 0, sumGz = 0;
float accelPeakG = 0, gyroPeakDps = 0;

// ===================== ULTRASONIC STATE =====================
volatile uint32_t echoRiseUs = 0;
volatile uint32_t echoWidthUs = 0;
volatile bool echoDone = false;
uint32_t ultraLastPingMs = 0;
// per-batch accumulators
float distMinCm = -1, distSumCm = 0;
int distHits = 0;

// ===================== VIBRATION STATE =====================
volatile uint32_t vibrationCount = 0;
volatile uint32_t lastVibrationUs = 0;

// ===================== BATCH =====================
uint32_t batchSeq = 0;
uint32_t lastBatchMs = 0;

// ---------------------------------------------------------------
// Interrupts
// ---------------------------------------------------------------
void IRAM_ATTR onVibration() {
  uint32_t now = micros();
  if (now - lastVibrationUs > 5000) {      // 5 ms debounce
    vibrationCount = vibrationCount + 1;
    lastVibrationUs = now;
  }
}

void IRAM_ATTR onEcho() {
  uint32_t now = micros();
  if (digitalRead(ULTRA_ECHO_PIN)) {
    echoRiseUs = now;
  } else if (echoRiseUs != 0) {
    echoWidthUs = now - echoRiseUs;
    echoDone = true;
  }
}

// ---------------------------------------------------------------
// GPS (NMEA parser: RMC + GGA + GSV)
// ---------------------------------------------------------------
bool nmeaChecksumOk(const char *s) {
  if (s[0] != '$') return false;
  const char *star = strchr(s, '*');
  if (!star || !isxdigit((unsigned char)star[1]) || !isxdigit((unsigned char)star[2])) return false;
  uint8_t sum = 0;
  for (const char *p = s + 1; p < star; p++) sum ^= (uint8_t)*p;
  return sum == (uint8_t)strtoul(star + 1, nullptr, 16);
}

// Copies field number `index` (0 = "$GPRMC") into out. Returns false if missing.
bool nmeaField(const char *s, int index, char *out, size_t outSize) {
  int field = 0;
  const char *p = s;
  while (*p && field < index) {
    if (*p == ',') field++;
    if (*p == '*') return false;
    p++;
  }
  if (field != index) return false;
  size_t n = 0;
  while (*p && *p != ',' && *p != '*' && n + 1 < outSize) out[n++] = *p++;
  out[n] = '\0';
  return true;
}

bool nmeaCoordinate(const char *value, const char *hemi, double &out) {
  if (value[0] == '\0') return false;
  double raw = atof(value);
  int deg = (int)(raw / 100);
  double result = deg + (raw - deg * 100.0) / 60.0;
  if (hemi[0] == 'S' || hemi[0] == 'W') result = -result;
  out = result;
  return true;
}

void handleGpsSentence(const char *s) {
  if (!nmeaChecksumOk(s) || strlen(s) < 7) return;
  gpsLastValidMs = millis();
  const char *type = s + 3;   // skip "$GP" / "$GN"
  char a[20], b[4], c[20], d[4], e[16];

  if (strncmp(type, "RMC", 3) == 0) {
    nmeaField(s, 2, b, sizeof(b));                 // A = valid, V = invalid
    if (b[0] == 'V') gpsFix = false;
    if (b[0] == 'A') {
      nmeaField(s, 3, a, sizeof(a)); nmeaField(s, 4, d, sizeof(d));
      nmeaField(s, 5, c, sizeof(c));
      char lonHemi[4]; nmeaField(s, 6, lonHemi, sizeof(lonHemi));
      double lat, lon;
      if (nmeaCoordinate(a, d, lat) && nmeaCoordinate(c, lonHemi, lon)) {
        gpsLat = lat; gpsLon = lon; gpsFix = true;
      }
      if (nmeaField(s, 7, e, sizeof(e)) && e[0]) gpsSpeedKmh = atof(e) * 1.852f;
    }
  } else if (strncmp(type, "GGA", 3) == 0) {
    nmeaField(s, 6, e, sizeof(e));                 // fix quality
    int quality = atoi(e);
    if (nmeaField(s, 7, e, sizeof(e)) && e[0]) gpsSatsUsed = atoi(e);
    if (quality > 0) {
      nmeaField(s, 2, a, sizeof(a)); nmeaField(s, 3, b, sizeof(b));
      nmeaField(s, 4, c, sizeof(c)); nmeaField(s, 5, d, sizeof(d));
      double lat, lon;
      if (nmeaCoordinate(a, b, lat) && nmeaCoordinate(c, d, lon)) {
        gpsLat = lat; gpsLon = lon; gpsFix = true;
      }
      if (nmeaField(s, 9, e, sizeof(e)) && e[0]) gpsAltM = atof(e);
    } else {
      gpsFix = false;
    }
  } else if (strncmp(type, "GSV", 3) == 0) {
    if (nmeaField(s, 3, e, sizeof(e)) && e[0]) gpsSatsView = atoi(e);
  }
}

void readGps() {
  while (Serial1.available()) {
    char ch = Serial1.read();
    if (ch == '$') {
      gpsLineLen = 0;
      gpsLine[gpsLineLen++] = ch;
    } else if (ch == '\n') {
      if (gpsLineLen > 0) {
        gpsLine[gpsLineLen] = '\0';
        handleGpsSentence(gpsLine);
      }
      gpsLineLen = 0;
    } else if (ch != '\r' && gpsLineLen > 0) {
      if (gpsLineLen < (int)sizeof(gpsLine) - 1) gpsLine[gpsLineLen++] = ch;
      else gpsLineLen = 0;   // too long: throw away
    }
  }
}

bool gpsConnected() {
  return gpsLastValidMs != 0 && millis() - gpsLastValidMs < GPS_TIMEOUT_MS;
}

// ---------------------------------------------------------------
// IMU (MPU-6050)
// ---------------------------------------------------------------
bool imuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(IMU_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool imuRead(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(IMU_ADDRESS);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(IMU_ADDRESS, (uint8_t)14) != 14) return false;
  uint8_t d[14];
  for (int i = 0; i < 14; i++) d[i] = Wire.read();
  auto rd16 = [&](int i) { return (int16_t)((d[i] << 8) | d[i + 1]); };
  ax = rd16(0) / 16384.0f;  ay = rd16(2) / 16384.0f;  az = rd16(4) / 16384.0f;   // +-2 g
  gx = rd16(8) / 131.0f;    gy = rd16(10) / 131.0f;   gz = rd16(12) / 131.0f;   // +-250 deg/s
  return true;
}

bool imuStart() {
  Wire.beginTransmission(IMU_ADDRESS);
  if (Wire.endTransmission() != 0) return false;
  if (!imuWrite(0x6B, 0x00)) return false;   // wake up
  if (!imuWrite(0x1B, 0x00)) return false;   // gyro +-250 deg/s
  if (!imuWrite(0x1C, 0x00)) return false;   // accel +-2 g
  delay(100);

  Serial.println("IMU: calibrating gyro, keep the board still...");
  float sx = 0, sy = 0, sz = 0;
  int n = 0;
  for (int i = 0; i < 100; i++) {
    float ax, ay, az, gx, gy, gz;
    if (imuRead(ax, ay, az, gx, gy, gz)) { sx += gx; sy += gy; sz += gz; n++; }
    delay(5);
  }
  if (n < 90) return false;
  gyroBiasX = sx / n; gyroBiasY = sy / n; gyroBiasZ = sz / n;
  Serial.println("IMU: ready");
  return true;
}

void sampleImu() {
  uint32_t now = millis();
  if (!imuReady) {
    if (now - imuLastRetryMs >= IMU_RETRY_MS) {
      imuLastRetryMs = now;
      imuReady = imuStart();
      if (!imuReady) Serial.println("IMU: not found (check SDA=GPIO17/TX2, SCL=GPIO16/RX2, power)");
    }
    return;
  }
  if (now - imuLastReadMs < IMU_INTERVAL_MS) return;
  imuLastReadMs = now;

  float ax, ay, az, gx, gy, gz;
  if (!imuRead(ax, ay, az, gx, gy, gz)) {
    imuReady = false;
    Serial.println("IMU: read failed, will retry");
    return;
  }
  gx -= gyroBiasX; gy -= gyroBiasY; gz -= gyroBiasZ;
  sumAx += ax; sumAy += ay; sumAz += az;
  sumGx += gx; sumGy += gy; sumGz += gz;
  imuSamples++;
  float aMag = sqrtf(ax * ax + ay * ay + az * az);
  float gMag = sqrtf(gx * gx + gy * gy + gz * gz);
  if (aMag > accelPeakG) accelPeakG = aMag;
  if (gMag > gyroPeakDps) gyroPeakDps = gMag;
}

// ---------------------------------------------------------------
// Ultrasonic (HC-SR04), non-blocking using the echo interrupt
// ---------------------------------------------------------------
void sampleUltrasonic() {
  uint32_t now = millis();
  if (now - ultraLastPingMs < ULTRA_INTERVAL_MS) return;
  ultraLastPingMs = now;

  // 1) collect the result of the previous ping
  if (echoDone) {
    float cm = echoWidthUs / 58.0f;
    if (cm >= 2.0f && cm <= 400.0f) {
      distSumCm += cm;
      distHits++;
      if (distMinCm < 0 || cm < distMinCm) distMinCm = cm;
    }
  }
  // 2) fire a new ping
  noInterrupts();
  echoRiseUs = 0;
  echoDone = false;
  interrupts();
  digitalWrite(ULTRA_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRA_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRA_TRIG_PIN, LOW);
}

// ---------------------------------------------------------------
// Batch
// ---------------------------------------------------------------
void sendBatch() {
  noInterrupts();
  uint32_t shakes = vibrationCount;
  vibrationCount = 0;
  interrupts();

  bool gpsOk = gpsConnected();
  bool fix = gpsOk && gpsFix;
  bool imuOk = imuReady && imuSamples > 0;
  float n = imuSamples > 0 ? (float)imuSamples : 1.0f;
  float distAvg = distHits > 0 ? distSumCm / distHits : -1.0f;

  char body[300];
  snprintf(body, sizeof(body),
           "B,%lu,"
           "G,%d,%d,%.6f,%.6f,%.1f,%.1f,%d,%d,"
           "I,%d,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.3f,%.2f,"
           "U,%.1f,%.1f,%d,"
           "V,%lu",
           (unsigned long)batchSeq,
           gpsOk, fix, fix ? gpsLat : 0.0, fix ? gpsLon : 0.0,
           fix ? gpsAltM : 0.0f, fix ? gpsSpeedKmh : 0.0f,
           gpsOk ? gpsSatsUsed : 0, gpsOk ? gpsSatsView : 0,
           imuOk, sumAx / n, sumAy / n, sumAz / n, sumGx / n, sumGy / n, sumGz / n,
           imuOk ? accelPeakG : 0.0f, imuOk ? gyroPeakDps : 0.0f,
           distMinCm, distAvg, distHits,
           (unsigned long)shakes);

  uint8_t sum = 0;
  for (const char *p = body; *p; p++) sum ^= (uint8_t)*p;
  Serial2.printf("%s*%02X\n", body, sum);

  // Human-readable copy on the USB Serial Monitor (115200 baud)
  Serial.printf("\n--- batch #%lu ---\n", (unsigned long)batchSeq);
  if (!gpsOk) Serial.println("GPS        : no data (check wiring RX=23 TX=22, power)");
  else if (!fix) Serial.printf("GPS        : searching (used %d / in view %d) - needs open sky\n", gpsSatsUsed, gpsSatsView);
  else Serial.printf("GPS        : %.6f, %.6f  alt %.1f m  %.1f km/h  sats %d\n", gpsLat, gpsLon, gpsAltM, gpsSpeedKmh, gpsSatsUsed);
  if (imuOk) Serial.printf("IMU        : accel %.2f %.2f %.2f g | gyro %.1f %.1f %.1f deg/s | peak %.2f g\n",
                           sumAx / n, sumAy / n, sumAz / n, sumGx / n, sumGy / n, sumGz / n, accelPeakG);
  else Serial.println("IMU        : not available");
  if (distHits > 0) Serial.printf("Ultrasonic : min %.1f cm, avg %.1f cm (%d echoes)\n", distMinCm, distAvg, distHits);
  else Serial.println("Ultrasonic : no echo");
  Serial.printf("Vibration  : %lu shakes\n", (unsigned long)shakes);

  // reset per-batch accumulators
  batchSeq++;
  imuSamples = 0;
  sumAx = sumAy = sumAz = sumGx = sumGy = sumGz = 0;
  accelPeakG = gyroPeakDps = 0;
  distMinCm = -1; distSumCm = 0; distHits = 0;
}

// ---------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  Serial2.begin(115200, SERIAL_8N1, LINK_RX_PIN, LINK_TX_PIN);   // link to gateway

  Serial1.setRxBufferSize(1024);
  Serial1.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

  Wire.begin(IMU_SDA_PIN, IMU_SCL_PIN, 100000);
  Wire.setTimeOut(50);

  pinMode(ULTRA_TRIG_PIN, OUTPUT);
  digitalWrite(ULTRA_TRIG_PIN, LOW);
  pinMode(ULTRA_ECHO_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(ULTRA_ECHO_PIN), onEcho, CHANGE);

  pinMode(VIBRATION_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(VIBRATION_PIN), onVibration, CHANGE);

  delay(500);
  Serial.println("\n=== Sensor Node v2 started ===");
  imuReady = imuStart();
  if (!imuReady) Serial.println("IMU: not found yet, will retry every 5 s");
  imuLastRetryMs = millis();
  lastBatchMs = millis();
}

void loop() {
  readGps();
  sampleImu();
  sampleUltrasonic();

  if (millis() - lastBatchMs >= BATCH_INTERVAL_MS) {
    lastBatchMs += BATCH_INTERVAL_MS;
    if (millis() - lastBatchMs > BATCH_INTERVAL_MS) lastBatchMs = millis();  // fell behind: resync
    sendBatch();
  }
  delay(1);
}
