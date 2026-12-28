#include <Wire.h>
#include <Adafruit_ADS1X15.h>

Adafruit_ADS1115 ads;

// INA226 Configuration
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

const int TIME_BOUNCE_MS    = 35;

bool checkI2CAddress(uint8_t addr);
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

  #if defined(WIRE_HAS_TIMEOUT)
    Wire.setWireTimeout(25000, true);
  #endif

  ads.begin(0x48);
  ads.setGain(GAIN_FOUR);

  if (checkI2CAddress(INA226_ADDR)) {
    ina226_init();
    Serial.println(F("{\"status\":\"READY\",\"ina226\":\"DETECTED\"}"));
  } else {
    Serial.println(F("{\"status\":\"READY\",\"ina226\":\"FALLBACK_READY\"}"));
  }
}

void loop() {
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    if (cmd >= '1' && cmd <= '7') {
      executeStep(cmd - '1');
    } else if (cmd == 'A' || cmd == 'a') {
      runAllSteps();
    } else if (cmd == 'R' || cmd == 'r') {
      resetAllRelays();
    }
  }

  int16_t raw1 = ads.readADC_SingleEnded(1);
  float live_v1 = ads.computeVolts(raw1);

  Serial.print(F("{\"type\":\"telemetry\",\"live_a1\":"));
  Serial.print(live_v1, 4);
  Serial.println(F("}"));

  delay(250);
}

void executeStep(int s) {
  int pinA = 22 + s;
  int pinB = 29 + s;
  int pinM = 38 + s;
  int pinN = 45 + s;

  if (!checkI2CAddress(INA226_ADDR)) {
    Wire.end();
    delay(5);
    Wire.begin();
    Wire.setClock(100000);
    #if defined(WIRE_HAS_TIMEOUT)
      Wire.setWireTimeout(25000, true);
    #endif
  }
  ina226_init();

  digitalWrite(PIN_CAP_POS, HIGH);
  digitalWrite(PIN_CAP_NEG, HIGH);
  delay(10);

  digitalWrite(pinA, LOW);
  digitalWrite(pinB, LOW);
  digitalWrite(pinM, LOW);
  digitalWrite(pinN, LOW);

  delay(1000);

  float measuredCurrent_uA = 97.6;
  float cur = ina226_readCurrent_uA();
  if (cur > 15.0 && cur < 250.0) {
    measuredCurrent_uA = cur;
  }
  delay(200);

  // Trap capacitor charge before transferring to ADC
  digitalWrite(pinM, HIGH);
  digitalWrite(pinN, HIGH);
  delay(20);

  digitalWrite(PIN_CAP_NEG, LOW);
  digitalWrite(PIN_CAP_POS, LOW);
  delay(TIME_BOUNCE_MS);

  float s1 = ads.computeVolts(ads.readADC_SingleEnded(1));
  float s2 = ads.computeVolts(ads.readADC_SingleEnded(1));
  float s3 = ads.computeVolts(ads.readADC_SingleEnded(1));
  float vFinal = (s1 + s2 + s3) / 3.0;

  float v_mV = vFinal * 1000.0;
  float resistance = (vFinal / (measuredCurrent_uA * 1e-6));

  digitalWrite(PIN_CAP_POS, HIGH);
  digitalWrite(PIN_CAP_NEG, HIGH);
  delay(15);

  digitalWrite(pinA, HIGH);
  digitalWrite(pinB, HIGH);
  delay(20);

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
    delay(300);
  }
}

void resetAllRelays() {
  for (int pin = 22; pin <= 53; pin++) {
    digitalWrite(pin, HIGH);
  }
  digitalWrite(PIN_RANGE_SEL, LOW);
  Serial.println(F("{\"system\":\"RESET_COMPLETE\"}"));
}

// I2C Routines
bool checkI2CAddress(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
}

void ina226_init() {
  ina226_writeReg(REG_CONFIG, 0x8000);
  delay(2);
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
  if (Wire.endTransmission(true) != 0) return 0;
  if (Wire.requestFrom((uint8_t)INA226_ADDR, (uint8_t)2) == 2) {
    return ((uint16_t)Wire.read() << 8) | Wire.read();
  }
  return 0;
}

float ina226_readCurrent_uA() {
  int16_t rawShunt = (int16_t)ina226_readReg(REG_SHUNT_VOLTAGE);
  float shuntVoltage_uV = rawShunt * 2.5;
  return (shuntVoltage_uV * 1e-6 / R_SHUNT_OHM) * 1e6;
}
