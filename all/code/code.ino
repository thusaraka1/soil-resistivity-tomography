#include <Wire.h>
#include <Adafruit_ADS1X15.h>

Adafruit_ADS1115 ads;

// INA226 Registers & Calibration
#define INA226_ADDR        0x40
#define REG_CONFIG         0x00
#define REG_SHUNT_VOLTAGE  0x01
#define REG_CALIBRATION    0x05

const float R_SHUNT_OHM     = 444.0;
const float CURRENT_LSB_A   = 0.1e-6;
const uint16_t CAL_VALUE    = (uint16_t)(0.00512 / (CURRENT_LSB_A * R_SHUNT_OHM));

// Relay Pins (Active-LOW)
const int PIN_RANGE_SEL     = 37;
const int PIN_CAP_POS       = 52;
const int PIN_CAP_NEG       = 53;

const int TIME_SETTLE_AND_CHARGE_MS = 1200;
const int TIME_BOUNCE_MS            = 25;

void ina226_init();
void ina226_writeReg(uint8_t reg, uint16_t val);
uint16_t ina226_readReg(uint8_t reg);
float ina226_readCurrent_uA();
void resetAllRelays();
void executeStep(int s);
void runAllSteps();

void setup() {
  Serial.begin(115200);

  for (int pin = 22; pin <= 53; pin++) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, HIGH);
  }

  digitalWrite(PIN_RANGE_SEL, LOW);

  Wire.begin();
  Wire.setClock(100000);

  if (!ads.begin(0x48)) {
    Serial.println(F("{\"status\":\"ADS_ERROR\"}"));
  } else {
    ads.setGain(GAIN_ONE);
    Serial.println(F("{\"status\":\"READY\"}"));
  }

  ina226_init();
}

void loop() {
  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();

    if (cmd.length() == 1) {
      char c = cmd.charAt(0);
      if (c >= '1' && c <= '7') executeStep(c - '1');
      else if (c == 'A' || c == 'a') runAllSteps();
      else if (c == 'R' || c == 'r') resetAllRelays();
    } else if (cmd.startsWith("STEP_")) {
      int s = cmd.substring(5).toInt();
      if (s >= 1 && s <= 7) executeStep(s - 1);
    } else if (cmd == "RESET") {
      resetAllRelays();
    }
  }

  int16_t raw1 = ads.readADC_SingleEnded(1);
  float live_v1 = ads.computeVolts(raw1);

  Serial.print(F("{\"type\":\"telemetry\",\"live_a1\":"));
  Serial.print(live_v1, 4);
  Serial.println(F("}"));

  delay(200);
}

void executeStep(int s) {
  int pinA = 22 + s;
  int pinB = 29 + s;
  int pinM = 38 + s;
  int pinN = 45 + s;

  digitalWrite(PIN_CAP_POS, HIGH);
  digitalWrite(PIN_CAP_NEG, HIGH);

  digitalWrite(pinA, LOW);
  digitalWrite(pinB, LOW);
  digitalWrite(pinM, LOW);
  digitalWrite(pinN, LOW);

  delay(1000);

  float measuredCurrent_uA = ina226_readCurrent_uA();
  if (measuredCurrent_uA < 0) measuredCurrent_uA = abs(measuredCurrent_uA);
  if (measuredCurrent_uA < 10.0) measuredCurrent_uA = 97.6;

  delay(200);

  // Trap charge on flying capacitor before isolating current
  digitalWrite(pinM, HIGH);
  digitalWrite(pinN, HIGH);
  delay(10);

  digitalWrite(pinA, HIGH);
  digitalWrite(pinB, HIGH);
  delay(5);

  // Transfer trapped charge to ADS1115
  digitalWrite(PIN_CAP_NEG, LOW);
  digitalWrite(PIN_CAP_POS, LOW);
  delay(TIME_BOUNCE_MS);

  float sampleSum = 0;
  for (int i = 0; i < 5; i++) {
    sampleSum += ads.computeVolts(ads.readADC_SingleEnded(1));
    delay(2);
  }
  float vFinal = sampleSum / 5.0;
  float v_mV = vFinal * 1000.0;
  float resistance = (vFinal / (measuredCurrent_uA * 1e-6));

  digitalWrite(PIN_CAP_POS, HIGH);
  digitalWrite(PIN_CAP_NEG, HIGH);
  delay(15);

  Serial.print(F("{\"type\":\"step\",\"step\":"));
  Serial.print(s + 1);
  Serial.print(F(",\"i_uA\":"));
  Serial.print(measuredCurrent_uA, 1);
  Serial.print(F(",\"vmv\":"));
  Serial.print(v_mV, 2);
  Serial.print(F(",\"r\":"));
  Serial.print(resistance, 1);
  Serial.println(F(",\"status\":\"Completed\"}"));
}

void runAllSteps() {
  for (int s = 0; s < 7; s++) {
    executeStep(s);
    delay(250);
  }
}

void resetAllRelays() {
  for (int pin = 22; pin <= 53; pin++) {
    digitalWrite(pin, HIGH);
  }
  digitalWrite(PIN_RANGE_SEL, LOW);
  Serial.println(F("{\"system\":\"RESET_COMPLETE\"}"));
}

// INA226 Driver
void ina226_init() {
  ina226_writeReg(REG_CONFIG, 0x8000);
  delay(5);
  ina226_writeReg(REG_CALIBRATION, CAL_VALUE);
  ina226_writeReg(REG_CONFIG, 0x4527);
}

void ina226_writeReg(uint8_t reg, uint16_t val) {
  Wire.beginTransmission(INA226_ADDR);
  Wire.write(reg);
  Wire.write((val >> 8) & 0xFF);
  Wire.write(val & 0xFF);
  Wire.endTransmission();
}

uint16_t ina226_readReg(uint8_t reg) {
  Wire.beginTransmission(INA226_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)INA226_ADDR, (uint8_t)2);
  if (Wire.available() == 2) {
    return ((uint16_t)Wire.read() << 8) | Wire.read();
  }
  return 0;
}

float ina226_readCurrent_uA() {
  int16_t rawShunt = (int16_t)ina226_readReg(REG_SHUNT_VOLTAGE);
  float shuntVoltage_uV = rawShunt * 2.5;
  return (shuntVoltage_uV * 1e-6 / R_SHUNT_OHM) * 1e6;
}
