#include <Wire.h>
#include <Adafruit_ADS1X15.h>

Adafruit_ADS1115 ads;

// I2C Configuration
const uint8_t INA226_ADDR = 0x40;
const float R_SHUNT_OHMS  = 444.0;

// Survey Baseline Configuration
const float BASE_A_DIST = 0.50;

// Switching Timing Configuration (ms)
const unsigned long CHARGE_TIME_MS = 2000;
const unsigned long READ_HOLD_MS   = 500;
const unsigned long INTER_STEP_MS  = 800;

// Capacitor Transfer Relays (Board 2)
const int PIN_CAP_POS = 52;
const int PIN_CAP_NEG = 53;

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

// 12-Point Wenner Array Switching Matrix
const SurveyStep surveyTable[12] = {
  // Level 1: n = 1
  { 1,  1, 1, 2, 3,  4, 22, 29, 38, 45 },
  { 2,  1, 2, 3, 4,  5, 23, 30, 39, 46 },
  { 3,  1, 3, 4, 5,  6, 24, 31, 40, 47 },
  { 4,  1, 4, 5, 6,  7, 25, 32, 41, 48 },
  { 5,  1, 5, 6, 7,  8, 26, 33, 42, 49 },
  { 6,  1, 6, 7, 8,  9, 27, 34, 43, 50 },
  { 7,  1, 7, 8, 9, 10, 28, 35, 44, 51 },

  // Level 2: n = 2
  { 8,  2, 1, 3, 5,  7, 22, 32, 39, 47 },
  { 9,  2, 2, 4, 6,  8, 23, 33, 40, 48 },
  { 10, 2, 3, 5, 7,  9, 24, 34, 41, 49 },
  { 11, 2, 4, 6, 8, 10, 25, 35, 42, 50 },

  // Level 3: n = 3
  { 12, 3, 1, 4, 7, 10, 22, 35, 40, 49 }
};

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
  if (Wire.endTransmission(false) != 0) {
    return 0.0;
  }

  Wire.requestFrom(INA226_ADDR, (uint8_t)2);
  if (Wire.available() == 2) {
    int16_t rawShunt = (Wire.read() << 8) | Wire.read();
    float vShunt_mV = rawShunt * 0.0025;
    float current_uA = (vShunt_mV / R_SHUNT_OHMS) * 1000.0;
    return current_uA > 0.0 ? current_uA : 0.0;
  }
  return 0.0;
}

void setup() {
  Serial.begin(115200);

  for (int pin = 22; pin <= 53; pin++) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, HIGH);
  }

  Wire.begin();
  Wire.setClock(100000);

  initINA226();

  if (!ads.begin(0x48)) {
    Serial.println(F("{\"status\":\"ADS_ERROR\"}"));
  } else {
    ads.setGain(GAIN_FOUR);
    Serial.println(F("{\"status\":\"SYSTEM_ONLINE_12_POINT\"}"));
  }
}

void loop() {
  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();

    if (cmd.equalsIgnoreCase("A")) {
      runFull12PointSurvey();
    } else if (cmd.equalsIgnoreCase("R")) {
      resetAllRelays();
    } else {
      int stepVal = cmd.toInt();
      if (stepVal >= 1 && stepVal <= 12) {
        executeStepIndex(stepVal - 1);
      }
    }
  }

  int16_t raw = ads.readADC_SingleEnded(1);
  float live_v = ads.computeVolts(raw);
  float live_i = readInjectedCurrentUA();

  Serial.print(F("{\"type\":\"telemetry\",\"live_a1\":"));
  Serial.print(live_v, 4);
  Serial.print(F(",\"live_i\":"));
  Serial.print(live_i, 2);
  Serial.println(F("}"));

  delay(250);
}

void executeStepIndex(int idx) {
  const SurveyStep& s = surveyTable[idx];

  digitalWrite(PIN_CAP_POS, HIGH);
  digitalWrite(PIN_CAP_NEG, HIGH);
  delay(10);

  // Soft-start: close return and potential taps before injecting current
  digitalWrite(s.pinB, LOW);
  digitalWrite(s.pinM, LOW);
  digitalWrite(s.pinN, LOW);
  delay(20);

  digitalWrite(s.pinA, LOW);

  delay(CHARGE_TIME_MS - 400);
  
  float currentSum = 0;
  for (int i = 0; i < 4; i++) {
    currentSum += readInjectedCurrentUA();
    delay(20);
  }
  float live_current_uA = currentSum / 4.0;
  float current_A = (live_current_uA > 5.0) ? (live_current_uA * 1e-6) : (97.5 * 1e-6);

  delay(320);

  // Trap potential on flying capacitor, then cut current
  digitalWrite(s.pinM, HIGH);
  digitalWrite(s.pinN, HIGH);
  delay(25);

  digitalWrite(s.pinA, HIGH);
  digitalWrite(s.pinB, HIGH);
  delay(25);

  // Transfer trapped voltage to ADS1115
  digitalWrite(PIN_CAP_NEG, LOW);
  digitalWrite(PIN_CAP_POS, LOW);
  delay(40);

  float vSum = 0;
  for (int i = 0; i < 4; i++) {
    vSum += ads.computeVolts(ads.readADC_SingleEnded(1));
    delay(2);
  }
  float vFinal     = vSum / 4.0;
  float v_mV       = vFinal * 1000.0;
  float resistance = vFinal / current_A;

  // Apparent Resistivity: rho_a = 2 * pi * (n * a) * R
  float effective_a = s.nLevel * BASE_A_DIST;
  float rho_a       = 2.0 * 3.14159265 * effective_a * resistance;

  if (READ_HOLD_MS > 45) {
    delay(READ_HOLD_MS - 45);
  }

  digitalWrite(PIN_CAP_POS, HIGH);
  digitalWrite(PIN_CAP_NEG, HIGH);
  delay(20);

  Serial.print(F("{\"type\":\"step\",\"step\":"));
  Serial.print(s.stepNum);
  Serial.print(F(",\"level\":"));
  Serial.print(s.nLevel);
  Serial.print(F(",\"rods\":\""));
  Serial.print(s.rodA); Serial.print('-');
  Serial.print(s.rodM); Serial.print('-');
  Serial.print(s.rodN); Serial.print('-');
  Serial.print(s.rodB);
  Serial.print(F("\",\"i_uA\":"));
  Serial.print(live_current_uA, 2);
  Serial.print(F(",\"vmv\":"));
  Serial.print(v_mV, 2);
  Serial.print(F(",\"r\":"));
  Serial.print(resistance, 1);
  Serial.print(F(",\"rho_a\":"));
  Serial.print(rho_a, 1);
  Serial.println(F(",\"status\":\"Completed\"}"));
}

void runFull12PointSurvey() {
  for (int i = 0; i < 12; i++) {
    executeStepIndex(i);
    delay(INTER_STEP_MS);
  }
}

void resetAllRelays() {
  for (int pin = 22; pin <= 53; pin++) {
    digitalWrite(pin, HIGH);
  }
  Serial.println(F("{\"system\":\"RESET_COMPLETE\"}"));
}
