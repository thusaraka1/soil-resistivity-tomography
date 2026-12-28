#include <Wire.h>
#include <Adafruit_ADS1X15.h>

Adafruit_ADS1115 ads;

// I2C Current Sensor Configuration
const uint8_t INA226_ADDR = 0x40;
const float R_SHUNT_OHMS  = 477.0;

// Analog Pins for 3-Level Moisture Monitoring
const int PIN_MOIST_TOP = A8;
const int PIN_MOIST_MID = A9;
const int PIN_MOIST_BOT = A10;

// Moisture Sensor Calibration (10-bit ADC)
const int MOIST_AIR_RAW = 820;
const int MOIST_WET_RAW = 280;

// Operational Survey Defaults
bool useLiveSensor   = false;
float fixedCurrentUA = 97.5;
float BASE_A_DIST    = 0.05;

// Anti-Polarization Timing (ms)
const unsigned long CHARGE_TIME_MS = 800;
const unsigned long INTER_STEP_MS  = 800;

// Flying Capacitor Relays (Board 2)
const int PIN_CAP_POS = 52;
const int PIN_CAP_NEG = 53;
const int PIN_ZERO_M  = 39;
const int PIN_ZERO_N  = 45;

struct SurveyStep {
  uint8_t stepNum;
  uint8_t nLevel;
  uint8_t rodA;
  uint8_t rodM;
  uint8_t rodN;
  uint8_t rodB;
  uint8_t pinA;
  uint8_t pinB;
  uint8_t pinM;
  uint8_t pinN;
};

// 12-Point Wenner Sequence Table
const SurveyStep surveyTable[12] = {
  // Level 1: n = 1 (a = 5 cm)
  { 1,  1, 1, 2, 3,  4, 22, 29, 38, 45 },
  { 2,  1, 2, 3, 4,  5, 23, 30, 39, 46 },
  { 3,  1, 3, 4, 5,  6, 24, 31, 40, 47 },
  { 4,  1, 4, 5, 6,  7, 25, 32, 41, 48 },
  { 5,  1, 5, 6, 7,  8, 26, 33, 42, 49 },
  { 6,  1, 6, 7, 8,  9, 27, 34, 43, 50 },
  { 7,  1, 7, 8, 9, 10, 28, 35, 44, 51 },

  // Level 2: n = 2 (2a = 10 cm)
  { 8,  2, 1, 3, 5,  7, 22, 32, 39, 47 },
  { 9,  2, 2, 4, 6,  8, 23, 33, 40, 48 },
  { 10, 2, 3, 5, 7,  9, 24, 34, 41, 49 },
  { 11, 2, 4, 6, 8, 10, 25, 35, 42, 50 },

  // Level 3: n = 3 (3a = 15 cm)
  { 12, 3, 1, 4, 7, 10, 22, 35, 40, 49 }
};

void resetAllRelays() {
  for (int pin = 22; pin <= 53; pin++) {
    digitalWrite(pin, HIGH);
  }
}

void zeroFlyingCapacitor() {
  resetAllRelays();
  digitalWrite(PIN_ZERO_M, LOW);
  digitalWrite(PIN_ZERO_N, LOW);
  delay(50);
  digitalWrite(PIN_ZERO_M, HIGH);
  digitalWrite(PIN_ZERO_N, HIGH);
  delay(20);

  digitalWrite(PIN_ZERO_M, LOW);
  digitalWrite(PIN_ZERO_N, LOW);
  delay(50);
  digitalWrite(PIN_ZERO_M, HIGH);
  digitalWrite(PIN_ZERO_N, HIGH);
  delay(20);
}

void initINA226() {
  Wire.beginTransmission(INA226_ADDR);
  Wire.write(0x00);
  Wire.write(0x45);
  Wire.write(0x27);
  Wire.endTransmission();
}

float readInjectedCurrentUA() {
  Wire.beginTransmission(INA226_ADDR);
  Wire.write(0x01);
  if (Wire.endTransmission(false) != 0) return 0.0;

  Wire.requestFrom(INA226_ADDR, (uint8_t)2);
  if (Wire.available() == 2) {
    int16_t rawShunt = (Wire.read() << 8) | Wire.read();
    float vShunt_mV = rawShunt * 0.0025;
    float current_uA = (vShunt_mV / R_SHUNT_OHMS) * 1000.0;
    return current_uA > 0.0 ? current_uA : 0.0;
  }
  return 0.0;
}

float convertToMoisturePercent(int rawAdc) {
  rawAdc = constrain(rawAdc, MOIST_WET_RAW, MOIST_AIR_RAW);
  float pct = ((float)(MOIST_AIR_RAW - rawAdc) / (float)(MOIST_AIR_RAW - MOIST_WET_RAW)) * 100.0;
  return constrain(pct, 0.0, 100.0);
}

void executeStepIndex(int idx);
void runFull12PointSurvey();

void processCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  if (cmd.equalsIgnoreCase("A")) {
    runFull12PointSurvey();
  } else if (cmd.equalsIgnoreCase("M0")) {
    useLiveSensor = false;
    Serial.println(F("{\"config\":\"MODE_FIXED\"}"));
  } else if (cmd.equalsIgnoreCase("M1")) {
    useLiveSensor = true;
    Serial.println(F("{\"config\":\"MODE_LIVE\"}"));
  } else if (cmd.startsWith("I:") || cmd.startsWith("i:")) {
    float val = cmd.substring(2).toFloat();
    if (val > 0.0) {
      fixedCurrentUA = val;
      Serial.print(F("{\"config\":\"CURRENT_SET\",\"val\":"));
      Serial.print(fixedCurrentUA);
      Serial.println(F("}"));
    }
  } else if (cmd.startsWith("A:") || cmd.startsWith("a:")) {
    float val = cmd.substring(2).toFloat();
    if (val > 0.0) BASE_A_DIST = val;
  } else if (cmd.equalsIgnoreCase("R")) {
    resetAllRelays();
    Serial.println(F("{\"system\":\"RESET_COMPLETE\"}"));
  } else {
    int stepVal = cmd.toInt();
    if (stepVal >= 1 && stepVal <= 12) {
      executeStepIndex(stepVal - 1);
    }
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);

  for (int pin = 22; pin <= 53; pin++) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, HIGH);
  }

  pinMode(PIN_MOIST_TOP, INPUT);
  pinMode(PIN_MOIST_MID, INPUT);
  pinMode(PIN_MOIST_BOT, INPUT);

  Wire.begin();
  Wire.setClock(100000);

  initINA226();

  if (!ads.begin(0x48)) {
    Serial.println(F("{\"status\":\"ADS_ERROR\"}"));
  } else {
    ads.setGain(GAIN_SIXTEEN);
    Serial.println(F("{\"status\":\"ONLINE\"}"));
  }
}

unsigned long lastTelemetryTime = 0;

void loop() {
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    processCommand(input);
  }

  if (millis() - lastTelemetryTime >= 250) {
    lastTelemetryTime = millis();
    int16_t raw = ads.readADC_SingleEnded(1);
    float live_v = ads.computeVolts(raw);
    float live_i = useLiveSensor ? readInjectedCurrentUA() : fixedCurrentUA;

    float mTop = convertToMoisturePercent(analogRead(PIN_MOIST_TOP));
    float mMid = convertToMoisturePercent(analogRead(PIN_MOIST_MID));
    float mBot = convertToMoisturePercent(analogRead(PIN_MOIST_BOT));
    float mAvg = (mTop + mMid + mBot) / 3.0;
    float mDiff = abs(mTop - mBot);

    Serial.print(F("{\"type\":\"telemetry\",\"live_a1\":"));
    Serial.print(live_v, 4);
    Serial.print(F(",\"live_i\":"));
    Serial.print(live_i, 2);
    Serial.print(F(",\"mode\":\""));
    Serial.print(useLiveSensor ? F("LIVE") : F("FIXED"));
    Serial.print(F("\",\"m_top\":"));
    Serial.print(mTop, 1);
    Serial.print(F(",\"m_mid\":"));
    Serial.print(mMid, 1);
    Serial.print(F(",\"m_bot\":"));
    Serial.print(mBot, 1);
    Serial.print(F(",\"m_avg\":"));
    Serial.print(mAvg, 1);
    Serial.print(F(",\"m_diff\":"));
    Serial.print(mDiff, 1);
    Serial.println(F("\"}"));
  }
}

void runFull12PointSurvey() {
  for (int i = 0; i < 12; i++) {
    if (Serial.available() > 0) {
      String check = Serial.readStringUntil('\n');
      check.trim();
      if (check.equalsIgnoreCase("R")) {
        resetAllRelays();
        Serial.println(F("{\"system\":\"ABORTED\"}"));
        return;
      }
    }
    executeStepIndex(i);
    delay(INTER_STEP_MS);
  }
}

// Trimmed Mean ADC Reading
float readADC_TrimmedMean(int numSamples) {
  float samples[48];
  if (numSamples > 48) numSamples = 48;

  for (int i = 0; i < numSamples; i++) {
    samples[i] = ads.computeVolts(ads.readADC_SingleEnded(1));
    delay(3);
  }

  for (int i = 1; i < numSamples; i++) {
    float key = samples[i];
    int j = i - 1;
    while (j >= 0 && samples[j] > key) {
      samples[j + 1] = samples[j];
      j--;
    }
    samples[j + 1] = key;
  }

  int trimStart = numSamples / 4;
  int trimEnd   = numSamples - trimStart;
  float trimSum = 0;
  for (int i = trimStart; i < trimEnd; i++) {
    trimSum += samples[i];
  }
  return trimSum / (float)(trimEnd - trimStart);
}

// Single Polarity Measurement
float measureSinglePolarity(uint8_t injPin, uint8_t retPin,
                            uint8_t mPin, uint8_t nPin,
                            unsigned long chargeMs) {
  zeroFlyingCapacitor();

  // Measure spontaneous potential (SP) baseline
  digitalWrite(mPin, LOW);
  digitalWrite(nPin, LOW);
  delay(150);
  digitalWrite(mPin, HIGH);
  digitalWrite(nPin, HIGH);
  delay(20);

  digitalWrite(PIN_CAP_NEG, LOW);
  digitalWrite(PIN_CAP_POS, LOW);
  delay(50);
  float vSP = readADC_TrimmedMean(16);
  digitalWrite(PIN_CAP_POS, HIGH);
  digitalWrite(PIN_CAP_NEG, HIGH);
  delay(20);

  zeroFlyingCapacitor();

  // Inject current
  digitalWrite(retPin, LOW);
  digitalWrite(mPin, LOW);
  digitalWrite(nPin, LOW);
  delay(20);
  digitalWrite(injPin, LOW);

  if (useLiveSensor) {
    delay(chargeMs / 2);
    delay(chargeMs / 2);
  } else {
    delay(chargeMs);
  }

  // Trap voltage and transfer to ADC
  digitalWrite(mPin, HIGH);
  digitalWrite(nPin, HIGH);
  delay(30);
  digitalWrite(injPin, HIGH);
  digitalWrite(retPin, HIGH);
  delay(30);

  digitalWrite(PIN_CAP_NEG, LOW);
  digitalWrite(PIN_CAP_POS, LOW);
  delay(50);
  float vTotal = readADC_TrimmedMean(32);

  resetAllRelays();
  return vTotal - vSP;
}

// Execute Single Survey Step
void executeStepIndex(int idx) {
  const SurveyStep& s = surveyTable[idx];

  resetAllRelays();
  delay(30);

  float mTopSum = 0, mMidSum = 0, mBotSum = 0;
  for (int i = 0; i < 8; i++) {
    mTopSum += analogRead(PIN_MOIST_TOP);
    mMidSum += analogRead(PIN_MOIST_MID);
    mBotSum += analogRead(PIN_MOIST_BOT);
    delay(3);
  }
  float mTop = convertToMoisturePercent((int)(mTopSum / 8.0));
  float mMid = convertToMoisturePercent((int)(mMidSum / 8.0));
  float mBot = convertToMoisturePercent((int)(mBotSum / 8.0));
  float mAvg = (mTop + mMid + mBot) / 3.0;
  float mDiff = abs(mTop - mBot);

  // Forward and reverse polarity to cancel SP
  float vFwd = measureSinglePolarity(s.pinA, s.pinB, s.pinM, s.pinN, CHARGE_TIME_MS);
  float vRev = measureSinglePolarity(s.pinB, s.pinA, s.pinM, s.pinN, CHARGE_TIME_MS);
  float vTrue = abs((vFwd - vRev) / 2.0);

  if (vTrue < 0.0001) {
    float vFwd2 = measureSinglePolarity(s.pinA, s.pinB, s.pinM, s.pinN, CHARGE_TIME_MS * 2);
    float vRev2 = measureSinglePolarity(s.pinB, s.pinA, s.pinM, s.pinN, CHARGE_TIME_MS * 2);
    float vTrue2 = abs((vFwd2 - vRev2) / 2.0);
    if (vTrue2 > vTrue) vTrue = vTrue2;
  }

  if (vTrue < 0.000010) vTrue = 0.000010;

  float activeCurrentUA = fixedCurrentUA;
  float v_mV       = vTrue * 1000.0;
  float current_A  = activeCurrentUA * 1e-6;
  float current_mA = activeCurrentUA / 1000.0;
  float resistance = vTrue / current_A;

  float effective_a = s.nLevel * BASE_A_DIST;
  float rho_a       = 2.0 * 3.14159265 * effective_a * resistance;

  Serial.print(F("{\"type\":\"step\",\"step\":"));
  Serial.print(s.stepNum);
  Serial.print(F(",\"level\":"));
  Serial.print(s.nLevel);
  Serial.print(F(",\"rods\":\"E"));
  Serial.print(s.rodA); Serial.print(F("-E"));
  Serial.print(s.rodM); Serial.print(F("-E"));
  Serial.print(s.rodN); Serial.print(F("-E"));
  Serial.print(s.rodB);
  Serial.print(F("\",\"spacing_cm\":"));
  Serial.print(s.nLevel * 5);
  Serial.print(F(",\"mode\":\""));
  Serial.print(useLiveSensor ? F("LIVE") : F("FIXED"));
  Serial.print(F("\",\"i_mA\":"));
  Serial.print(current_mA, 4);
  Serial.print(F(",\"vmv\":"));
  Serial.print(v_mV, 2);
  Serial.print(F(",\"r\":"));
  Serial.print(resistance, 1);
  Serial.print(F(",\"rho_a\":"));
  Serial.print(rho_a, 2);
  Serial.print(F(",\"m_top\":"));
  Serial.print(mTop, 1);
  Serial.print(F(",\"m_mid\":"));
  Serial.print(mMid, 1);
  Serial.print(F(",\"m_bot\":"));
  Serial.print(mBot, 1);
  Serial.print(F(",\"m_avg\":"));
  Serial.print(mAvg, 1);
  Serial.print(F(",\"m_diff\":"));
  Serial.print(mDiff, 1);
  Serial.println(F(",\"status\":\"GOOD\"}"));
}
