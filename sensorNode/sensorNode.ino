const int lightPin = 34;
const int vibrationPin = 35;
const int ultrasonicEchoPin = 27;
const int ultrasonicTrigPin = 26;

// UART pins
const int UART_TX = 19;
const int UART_RX = 21;

volatile unsigned long vibrationCount = 0;
volatile unsigned long lastVibrationTime = 0;

void IRAM_ATTR countVibration() {
  unsigned long now = micros();

  if (now - lastVibrationTime > 5000) {
    vibrationCount++;
    lastVibrationTime = now;
  }
}

void setup() {
  Serial.begin(115200);

  // UART communication with Gateway
  Serial2.begin(115200, SERIAL_8N1, UART_RX, UART_TX);

  delay(1000);

  pinMode(vibrationPin, INPUT);

  attachInterrupt(
    digitalPinToInterrupt(vibrationPin),
    countVibration,
    CHANGE
  );

  pinMode(ultrasonicTrigPin, OUTPUT);
  digitalWrite(ultrasonicTrigPin, LOW);
  pinMode(ultrasonicEchoPin, INPUT);

  Serial.println("Sensor Node Started");
}

void loop() {
  // Read light
  int lightValue = analogRead(lightPin);

  // Read ultrasonic
  digitalWrite(ultrasonicTrigPin, LOW);
  delayMicroseconds(2);

  digitalWrite(ultrasonicTrigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(ultrasonicTrigPin, LOW);

  unsigned long echoUs = pulseIn(
    ultrasonicEchoPin,
    HIGH,
    30000
  );

  float distance = echoUs ? echoUs / 58.0 : -1.0;

  // Collect vibration changes
  noInterrupts();
  unsigned long vibrationValue = vibrationCount;
  vibrationCount = 0;
  interrupts();

  // Send all sensor readings to Gateway
  Serial2.printf(
    "S,%d,%lu,%.1f\n",
    lightValue,
    vibrationValue,
    distance
  );

  // Also display readings on Sensor Node USB monitor
  Serial.printf("Light: %d\n", lightValue);
  Serial.printf("Vibration: %lu changes/sec\n", vibrationValue);

  if (echoUs) {
    Serial.printf("Ultrasonic: %.1f cm\n", distance);
  } else {
    Serial.println("Ultrasonic: no echo");
  }

  Serial.println("--------------------");

  delay(1000);
}