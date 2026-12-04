#include <Wire.h>
#include <math.h>

const int lightPin = 27;
const int vibrationPin = 25;
const int gyroSdaPin = 33;
const int gyroSclPin = 32;
const int ultrasonicEchoPin = 35;
const int ultrasonicTrigPin = 34;

const uint8_t mpuAddress = 0x68;

bool mpuReady = false;
float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;
float accelScale = 1.0f;

bool writeMPU(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(mpuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readMPURegister(uint8_t reg, uint8_t &value) {
  Wire.beginTransmission(mpuAddress);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(mpuAddress, (uint8_t)1) != 1) return false;

  value = Wire.read();
  return true;
}

int16_t signedWord(const uint8_t *data, int index) {
  uint16_t value = (uint16_t(data[index]) << 8) | data[index + 1];
  return static_cast<int16_t>(value);
}

bool readMotion(
  float &ax, float &ay, float &az,
  float &gx, float &gy, float &gz
) {
  Wire.beginTransmission(mpuAddress);
  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(mpuAddress, (uint8_t)14) != 14) return false;

  uint8_t data[14];
  for (int i = 0; i < 14; i++) data[i] = Wire.read();

  ax = signedWord(data, 0) / 16384.0f;
  ay = signedWord(data, 2) / 16384.0f;
  az = signedWord(data, 4) / 16384.0f;

  gx = signedWord(data, 8) / 131.0f;
  gy = signedWord(data, 10) / 131.0f;
  gz = signedWord(data, 12) / 131.0f;

  return true;
}

bool startMPU() {
  Wire.beginTransmission(mpuAddress);
  if (Wire.endTransmission() != 0) {
    Serial.println("MPU: no response at 0x68");
    return false;
  }

  uint8_t identity;
  if (!readMPURegister(0x75, identity)) {
    Serial.println("MPU: cannot read WHO_AM_I");
    return false;
  }
  Serial.printf("MPU WHO_AM_I: 0x%02X\n", identity);

  if (!writeMPU(0x6B, 0x00) ||  // Wake up
      !writeMPU(0x1B, 0x00) ||  // Gyro ±250 degrees/second
      !writeMPU(0x1C, 0x00)) {  // Accel ±2 g
    Serial.println("MPU: configuration failed");
    return false;
  }

  uint8_t gyroConfig, accelConfig;
  if (!readMPURegister(0x1B, gyroConfig) ||
      !readMPURegister(0x1C, accelConfig)) {
    Serial.println("MPU: cannot verify configuration");
    return false;
  }

  Serial.printf(
    "MPU config: gyro=0x%02X accel=0x%02X\n",
    gyroConfig, accelConfig
  );

  delay(100);
  return true;
}

bool calibrateMPU() {
  Serial.println("Calibrating MPU: keep the board still...");

  float sumAx = 0, sumAy = 0, sumAz = 0;
  float sumGx = 0, sumGy = 0, sumGz = 0;
  int samples = 0;

  // Allow a few failed reads, but do not get stuck forever.
  for (int attempt = 0; attempt < 250 && samples < 200; attempt++) {
    float ax, ay, az, gx, gy, gz;

    if (readMotion(ax, ay, az, gx, gy, gz)) {
      sumAx += ax;
      sumAy += ay;
      sumAz += az;
      sumGx += gx;
      sumGy += gy;
      sumGz += gz;
      samples++;
    }

    delay(5);
  }

  if (samples < 200) {
    Serial.println("MPU: calibration failed");
    return false;
  }

  float restAx = sumAx / samples;
  float restAy = sumAy / samples;
  float restAz = sumAz / samples;
  float restMagnitude =
    sqrtf(restAx * restAx + restAy * restAy + restAz * restAz);

  if (restMagnitude < 0.1f) {
    Serial.println("MPU: invalid acceleration reading");
    return false;
  }

  gyroBiasX = sumGx / samples;
  gyroBiasY = sumGy / samples;
  gyroBiasZ = sumGz / samples;
  accelScale = 1.0f / restMagnitude;

  Serial.printf("Raw acceleration at rest: %.2f g total\n", restMagnitude);
  Serial.printf(
    "Gyro bias: X=%.2f Y=%.2f Z=%.2f deg/s\n",
    gyroBiasX, gyroBiasY, gyroBiasZ
  );
  Serial.println("Calibration complete");
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(vibrationPin, INPUT);
  pinMode(ultrasonicTrigPin, OUTPUT);
  digitalWrite(ultrasonicTrigPin, LOW);
  pinMode(ultrasonicEchoPin, INPUT);

  if (!Wire.begin(gyroSdaPin, gyroSclPin, 100000)) {
    Serial.println("I2C failed to start");
    return;
  }

  Wire.setTimeOut(100);
  mpuReady = startMPU() && calibrateMPU();
}

void loop() {
  Serial.printf("Light: %d\n", analogRead(lightPin));
  Serial.printf("Vibration: %d\n", digitalRead(vibrationPin));

  digitalWrite(ultrasonicTrigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(ultrasonicTrigPin, LOW);

  unsigned long echoUs = pulseIn(ultrasonicEchoPin, HIGH, 30000);
  if (echoUs) {
    Serial.printf("Ultrasonic: %.1f cm\n", echoUs / 58.0);
  } else {
    Serial.println("Ultrasonic: no echo");
  }

  if (!mpuReady) {
    mpuReady = startMPU() && calibrateMPU();
  }

  if (mpuReady) {
    float ax, ay, az, gx, gy, gz;

    if (readMotion(ax, ay, az, gx, gy, gz)) {
      ax *= accelScale;
      ay *= accelScale;
      az *= accelScale;

      gx -= gyroBiasX;
      gy -= gyroBiasY;
      gz -= gyroBiasZ;

      Serial.printf(
        "Accel (g) X=%.2f Y=%.2f Z=%.2f | "
        "Gyro (deg/s) X=%.2f Y=%.2f Z=%.2f\n",
        ax, ay, az, gx, gy, gz
      );
    } else {
      Serial.println("MPU: motion read failed");
      mpuReady = false;
    }
  }

  Serial.println();
  delay(500);
}