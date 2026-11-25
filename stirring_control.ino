//EXEMPLAR DATA OUTPUT
//394.52\r\n
//395.18\r\n
//396.04\r\n
//It uses Serial.println(currentRPM, 2); to give the reading to 2dp and then adds a \r and \n (this is so that the Arduino knows that the number has been fully sent)

// STIRRING CONSTANT SET UP
// D10 connected to MOSFET Gate
const int motorPin = 10;
// Hall effect sensor on D2
const int hallPin = 2;
const float pulsesPerRev = 70.0f;

// Motor (plant) and sensor parameters
const float Kv = 250.0f;              // Motor speed constant (RPM per Volt)
const float T = 0.15f;                // Motor and load time constant (s)
const float supplyVoltage = 5.0f;     // Motor supply voltage (V)
const float RPMmax = 1500.0f;         // Max valid RPM (noise rejection threshold)
const unsigned long TminUs = (unsigned long)(60000000.0f / (RPMmax * pulsesPerRev));

// Desired control parameters ('Fast' design: wn = 1/T; use 0.5f / T for 'Smooth' design)
const float wn = 1.0f / T;
const float zeta = 1.0f;

// PI controller coefficients
const float wo = 1.0f / T;
const float Kp = (2.0f * zeta * wn / wo - 1.0f) / Kv;
const float KI = (wn * wn) / (Kv * wo);
const float freqToRPM = 60.0f / pulsesPerRev;

// Timing constants
const unsigned long controlIntervalUs = 10000;   // 10 ms (100 Hz) PI loop period
const unsigned long stallTimeoutUs = 100000;     // 0.1 s timeout -> 0 RPM
const unsigned long rpmReportIntervalMs = 250;   // TX reporting cadence

// Shared ISR variables
volatile unsigned long lastPulseTimeUs = 0;
volatile unsigned long prevPulseTimeUs = 0;
volatile float filteredFreqHz = 0.0f;
volatile bool newPulseAvailable = false;

// Controller and serial state
unsigned long lastControlTimeUs = 0;
unsigned long lastRPMReportTimeMs = 0;

float targetRPM = 0.0f;
float currentRPM = 0.0f;
float kiIntegralError = 0.0f;

char serialBuffer[16];
size_t serialIndex = 0;

void countPulse() {
  unsigned long nowUs = micros();
  unsigned long dtUs = nowUs - prevPulseTimeUs;

  if (dtUs > TminUs) { // Reject high-frequency sensor noise
    float instantFreq = 1000000.0f / (float)dtUs;
    filteredFreqHz = 0.75f * filteredFreqHz + 0.25f * instantFreq;
    prevPulseTimeUs = nowUs;
    lastPulseTimeUs = nowUs;
    newPulseAvailable = true;
  }
}

void serialSetUp() {
  Serial.begin(115200); // RX / TX connected to the other Arduino
}

void motorSetUp() {
  pinMode(motorPin, OUTPUT);
  pinMode(hallPin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(hallPin), countPulse, RISING);
  analogWrite(motorPin, 0);

  unsigned long nowUs = micros();
  lastPulseTimeUs = nowUs;
  prevPulseTimeUs = nowUs;
  lastControlTimeUs = nowUs;
  lastRPMReportTimeMs = millis();
}

void applyReceivedRPMToken() {
  serialBuffer[serialIndex] = '\0';
  serialIndex = 0;

  if (serialBuffer[0] == '\0') return;

  bool sawDigit = false;
  bool sawDecimal = false;

  // Accepts 2-decimal-place numbers (e.g. "500.00") as well as integers ("500")
  for (size_t i = 0; serialBuffer[i] != '\0'; i++) {
    char c = serialBuffer[i];
    if (isDigit(c)) {
      sawDigit = true;
    } else if (c == '.' && !sawDecimal) {
      sawDecimal = true;
    } else {
      return;
    }
  }

  if (!sawDigit) return;

  float parsedRPM = atof(serialBuffer);
  targetRPM = constrain(parsedRPM, 0.0f, RPMmax);
}

// Checks RX for a new desired RPM (expects numbers like "500.00" terminated by '\n' or '\r')
void checkSerialRPM() {
  while (Serial.available() > 0) {
    char incoming = Serial.read();

    if (incoming == '\n' || incoming == '\r') {
      applyReceivedRPMToken();
    } else if (serialIndex < sizeof(serialBuffer) - 1) {
      serialBuffer[serialIndex++] = incoming;
    } else {
      serialIndex = 0;
    }
  }
}

// Safely reads latest pulse frequency and zeroes RPM if the shaft stops
void updateMeasuredRPM(unsigned long nowUs) {
  noInterrupts();
  unsigned long latestPulse = lastPulseTimeUs;
  float freqSnapshot = filteredFreqHz;
  interrupts();

  if (nowUs - latestPulse > stallTimeoutUs) {
    noInterrupts();
    filteredFreqHz = 0.0f;
    interrupts();
    currentRPM = 0.0f;
  } else {
    currentRPM = freqSnapshot * freqToRPM;
  }
}

// Runs closed-loop PI speed control at a fixed 10 ms interval
void updatePIControl() {
  unsigned long nowUs = micros();
  unsigned long elapsedUs = nowUs - lastControlTimeUs;
  if (elapsedUs < controlIntervalUs) return;

  float dtSeconds = elapsedUs * 1e-6f;
  lastControlTimeUs = nowUs;

  updateMeasuredRPM(nowUs);

  if (targetRPM <= 0.0f) {
    kiIntegralError = 0.0f;
    analogWrite(motorPin, 0);
    return;
  }

  float error = targetRPM - currentRPM;
  kiIntegralError += KI * error * dtSeconds;
  kiIntegralError = constrain(kiIntegralError, 0.0f, supplyVoltage); // Anti-windup clamp

  float motorVoltage = Kp * error + kiIntegralError;
  motorVoltage = constrain(motorVoltage, 0.0f, supplyVoltage);

  int pwmDuty = (int)round((motorVoltage / supplyVoltage) * 255.0f);
  pwmDuty = constrain(pwmDuty, 0, 255);
  analogWrite(motorPin, pwmDuty);
}

// Sends measured RPM as a 2-decimal-place number over TX
void sendRPM() {
  unsigned long nowMs = millis();
  if (nowMs - lastRPMReportTimeMs >= rpmReportIntervalMs) {
    lastRPMReportTimeMs = nowMs;
    Serial.println(currentRPM, 2);
  }
}

void setup() {
  serialSetUp();
  motorSetUp();
}

void loop() {
  checkSerialRPM();
  updatePIControl();
  sendRPM();
}
