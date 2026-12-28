// INA226 Micro-Current Measurement (Arduino Mega 2560, external shunt at 0x40)

#include <Wire.h>

// INA226 Registers
#define INA226_ADDR       0x40
#define REG_CONFIG        0x00
#define REG_SHUNT_VOLTAGE 0x01
#define REG_BUS_VOLTAGE   0x02
#define REG_POWER         0x03
#define REG_CURRENT       0x04
#define REG_CALIBRATION   0x05
#define REG_MASK_ENABLE   0x06
#define REG_ALERT_LIMIT   0x07
#define REG_MANUFACTURER  0xFE
#define REG_DIE_ID        0xFF

// Shunt & Calibration Parameters
const float R_SHUNT_OHM        = 444.0;
const float CURRENT_LSB_A      = 0.1e-6;
const uint16_t CAL_VALUE       = (uint16_t)(0.00512 / (CURRENT_LSB_A * R_SHUNT_OHM));
const float SHUNT_VOLTAGE_LSB  = 2.5e-6;
const float BUS_VOLTAGE_LSB    = 1.25e-3;

// AVG=128 samples, VBUSCT=8.244ms, VSHCT=8.244ms, Continuous shunt+bus
#define INA226_CONFIG     0x4DFF
#define READ_INTERVAL_MS  2000

void     ina226_writeRegister(uint8_t reg, uint16_t value);
uint16_t ina226_readRegister(uint8_t reg);
void     ina226_reset();
void     ina226_configure();
bool     ina226_isConnected();
float    ina226_readShuntVoltage_uV();
float    ina226_readBusVoltage_mV();
float    ina226_readCurrent_uA();
float    ina226_readCurrentFromShunt_uA();
void     i2c_scan();

unsigned long lastReadTime = 0;
uint32_t      sampleCount  = 0;
float         currentSum   = 0.0;
float         currentMin   = 1e6;
float         currentMax   = -1e6;

void setup() {
  Serial.begin(115200);
  while (!Serial) { ; }

  Serial.println();
  Serial.println(F("==================================================="));
  Serial.println(F("  INA226 Micro-Current Meter  (97.5 uA range)"));
  Serial.println(F("==================================================="));
  Serial.println();

  Wire.begin();
  Wire.setClock(100000);

  Serial.println(F("[STEP 1] Scanning I2C bus..."));
  i2c_scan();
  Serial.println();

  Serial.println(F("[STEP 2] Connecting to INA226..."));

  if (!ina226_isConnected()) {
    Serial.println(F("[ERROR] INA226 not found at address 0x40!"));
    Serial.println(F("  Possible fixes:"));
    Serial.println(F("  - Check wiring: SDA=pin20, SCL=pin21"));
    Serial.println(F("  - Check A0/A1 pins on module"));
    Serial.println(F("  - If I2C scan found a device at different address,"));
    Serial.println(F("    change INA226_ADDR in the code"));
    Serial.println();
    Serial.println(F("Halted. Fix wiring and reset."));
    while (1) { delay(1000); }
  }
  Serial.println(F("[OK] INA226 detected at 0x40"));

  uint16_t mfr = ina226_readRegister(REG_MANUFACTURER);
  uint16_t die = ina226_readRegister(REG_DIE_ID);
  Serial.print(F("  Manufacturer ID : 0x")); Serial.print(mfr, HEX);
  if (mfr == 0x5449) {
    Serial.println(F("  (TI - correct)"));
  } else {
    Serial.println(F("  (unexpected! may not be INA226)"));
  }
  Serial.print(F("  Die ID          : 0x")); Serial.println(die, HEX);

  Serial.println();
  Serial.println(F("[STEP 3] Configuring INA226..."));
  ina226_reset();
  delay(10);
  ina226_configure();

  Serial.println();
  Serial.println(F("-- Configuration Summary --"));
  Serial.print(F("  Shunt resistor  : ")); Serial.print(R_SHUNT_OHM, 1);  Serial.println(F(" ohm"));
  Serial.print(F("  Current LSB     : ")); Serial.print(CURRENT_LSB_A * 1e6, 3); Serial.println(F(" uA"));
  Serial.print(F("  CAL register    : ")); Serial.println(CAL_VALUE);
  Serial.println(F("  Averaging       : 128 samples"));
  Serial.println(F("  Conv. time      : 8.244 ms (shunt & bus)"));
  Serial.println(F("  Expected current: ~97.5 uA"));

  Serial.println();
  Serial.println(F("[STEP 4] Diagnostic check (waiting 2s for first conversion)..."));
  delay(2500);

  float testShunt = ina226_readShuntVoltage_uV();
  Serial.print(F("  Raw shunt voltage: "));
  Serial.print(testShunt, 2);
  Serial.println(F(" uV"));

  if (abs(testShunt) < 10.0) {
    Serial.println();
    Serial.println(F("  *** WARNING: Shunt voltage is near zero! ***"));
    Serial.println(F("  This usually means:"));
    Serial.println(F("  1. The onboard shunt resistor is too small (0.1 ohm)"));
    Serial.println(F("     -> You MUST replace it with 100 ohm"));
    Serial.println(F("  2. No current is flowing through IN+ to IN-"));
    Serial.println(F("  3. Wiring is incorrect"));
    Serial.println();
    Serial.println(F("  Expected shunt voltage at 97.5 uA with 100 ohm: ~9750 uV"));
    Serial.println(F("  Continuing anyway to show raw readings..."));
  } else {
    Serial.print(F("  Expected ~9750 uV, got "));
    Serial.print(testShunt, 1);
    Serial.println(F(" uV - looks reasonable!"));
  }

  Serial.println();
  Serial.println(F("-- Starting continuous readings --"));
  Serial.println(F("  #     Shunt(uV)    Bus(mV)   I_cal(uA)  I_shunt(uA)  Avg(uA)"));
  Serial.println(F("  -------------------------------------------------------------------"));

  lastReadTime = millis();
}

void loop() {
  if (millis() - lastReadTime >= READ_INTERVAL_MS) {
    lastReadTime = millis();
    sampleCount++;

    float shuntVoltage_uV  = ina226_readShuntVoltage_uV();
    float busVoltage_mV    = ina226_readBusVoltage_mV();
    float current_reg_uA   = ina226_readCurrent_uA();
    float current_shunt_uA = ina226_readCurrentFromShunt_uA();

    currentSum += current_reg_uA;
    if (current_reg_uA < currentMin) currentMin = current_reg_uA;
    if (current_reg_uA > currentMax) currentMax = current_reg_uA;
    float currentAvg = currentSum / sampleCount;

    Serial.print(F("  "));
    if (sampleCount < 10)   Serial.print(F(" "));
    if (sampleCount < 100)  Serial.print(F(" "));
    if (sampleCount < 1000) Serial.print(F(" "));
    Serial.print(sampleCount);
    Serial.print(F("  "));

    Serial.print(shuntVoltage_uV, 2);
    Serial.print(F("    "));
    Serial.print(busVoltage_mV, 2);
    Serial.print(F("    "));
    Serial.print(current_reg_uA, 2);
    Serial.print(F("      "));
    Serial.print(current_shunt_uA, 2);
    Serial.print(F("      "));
    Serial.println(currentAvg, 2);

    if (sampleCount % 10 == 0) {
      Serial.println(F("  -------------------------------------------------------------------"));
      Serial.print(F("  Stats -> Min: "));
      Serial.print(currentMin, 2);
      Serial.print(F(" uA | Max: "));
      Serial.print(currentMax, 2);
      Serial.print(F(" uA | Avg: "));
      Serial.print(currentAvg, 2);
      Serial.println(F(" uA"));
      Serial.println(F("  -------------------------------------------------------------------"));
    }
  }
}

void i2c_scan() {
  byte deviceCount = 0;

  for (byte addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    byte error = Wire.endTransmission();

    if (error == 0) {
      Serial.print(F("  Found device at 0x"));
      if (addr < 16) Serial.print(F("0"));
      Serial.print(addr, HEX);

      if (addr >= 0x40 && addr <= 0x4F) {
        Serial.print(F("  <- INA226 range"));
      }
      Serial.println();
      deviceCount++;
    }
  }

  if (deviceCount == 0) {
    Serial.println(F("  No I2C devices found!"));
    Serial.println(F("  Check: SDA=pin20, SCL=pin21, VCC, GND"));
  } else {
    Serial.print(F("  Total devices found: "));
    Serial.println(deviceCount);
  }
}

// INA226 I2C Helpers
void ina226_writeRegister(uint8_t reg, uint16_t value) {
  Wire.beginTransmission(INA226_ADDR);
  Wire.write(reg);
  Wire.write((value >> 8) & 0xFF);
  Wire.write(value & 0xFF);
  byte error = Wire.endTransmission();
  if (error != 0) {
    Serial.print(F("  [I2C ERROR] Write to reg 0x"));
    Serial.print(reg, HEX);
    Serial.print(F(" failed, error: "));
    Serial.println(error);
  }
}

uint16_t ina226_readRegister(uint8_t reg) {
  Wire.beginTransmission(INA226_ADDR);
  Wire.write(reg);
  byte error = Wire.endTransmission(false);

  if (error != 0) {
    Serial.print(F("  [I2C ERROR] Read from reg 0x"));
    Serial.print(reg, HEX);
    Serial.print(F(" failed, error: "));
    Serial.println(error);
    return 0;
  }

  uint8_t bytesReceived = Wire.requestFrom((uint8_t)INA226_ADDR, (uint8_t)2);

  if (bytesReceived != 2) {
    Serial.print(F("  [I2C ERROR] Expected 2 bytes, got: "));
    Serial.println(bytesReceived);
    return 0;
  }

  uint16_t value = 0;
  value  = (uint16_t)Wire.read() << 8;
  value |= (uint16_t)Wire.read();
  return value;
}

bool ina226_isConnected() {
  Wire.beginTransmission(INA226_ADDR);
  return (Wire.endTransmission() == 0);
}

void ina226_reset() {
  ina226_writeRegister(REG_CONFIG, 0x8000);
  delay(5);
  Serial.println(F("  INA226 reset complete"));
}

void ina226_configure() {
  ina226_writeRegister(REG_CALIBRATION, CAL_VALUE);

  uint16_t calBack = ina226_readRegister(REG_CALIBRATION);
  Serial.print(F("  CAL register: wrote "));
  Serial.print(CAL_VALUE);
  Serial.print(F(", read back "));
  Serial.print(calBack);
  if (calBack == CAL_VALUE) {
    Serial.println(F("  [OK]"));
  } else {
    Serial.println(F("  [MISMATCH!]"));
  }

  ina226_writeRegister(REG_CONFIG, INA226_CONFIG);

  uint16_t cfgBack = ina226_readRegister(REG_CONFIG);
  Serial.print(F("  Config reg  : wrote 0x"));
  Serial.print(INA226_CONFIG, HEX);
  Serial.print(F(", read back 0x"));
  Serial.print(cfgBack, HEX);
  if (cfgBack == INA226_CONFIG) {
    Serial.println(F("  [OK]"));
  } else {
    Serial.println(F("  [MISMATCH!]"));
  }
}

float ina226_readShuntVoltage_uV() {
  int16_t raw = (int16_t)ina226_readRegister(REG_SHUNT_VOLTAGE);
  return raw * 2.5;
}

float ina226_readBusVoltage_mV() {
  uint16_t raw = ina226_readRegister(REG_BUS_VOLTAGE);
  return raw * 1.25;
}

float ina226_readCurrent_uA() {
  int16_t raw = (int16_t)ina226_readRegister(REG_CURRENT);
  return raw * (CURRENT_LSB_A * 1e6);
}

float ina226_readCurrentFromShunt_uA() {
  float shuntVoltage_V = ina226_readShuntVoltage_uV() * 1e-6;
  float current_A = shuntVoltage_V / R_SHUNT_OHM;
  return current_A * 1e6;
}
