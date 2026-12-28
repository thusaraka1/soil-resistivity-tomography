#include <Wire.h>
#include <Adafruit_ADS1X15.h>

Adafruit_ADS1115 ads;

// Relay Control Pins (Active-LOW)
const int PIN_RANGE_SEL = 37;
const int PIN_CAP_POS   = 52;
const int PIN_CAP_NEG   = 53;

const float CURRENT_MA = 0.0976; // 97.6 uA

const int TIME_SETTLE_AND_CHARGE_MS = 1200;
const int TIME_BOUNCE_MS            = 25;

void setup() {
  Serial.begin(115200);

  for (int pin = 22; pin <= 53; pin++) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, HIGH);
  }

  digitalWrite(PIN_RANGE_SEL, LOW);

  Wire.begin();
  if (!ads.begin(0x48)) {
    Serial.println("{\"status\":\"ADS_ERROR\"}");
  } else {
    ads.setGain(GAIN_ONE);
    Serial.println("{\"status\":\"READY\"}");
  }
}

void loop() {
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    if (cmd >= '1' && cmd <= '7') {
      int stepIndex = cmd - '1';
      executeStep(stepIndex);
    } else if (cmd == 'A') {
      runAllSteps();
    } else if (cmd == 'R') {
      resetAllRelays();
    }
  }

  int16_t raw1 = ads.readADC_SingleEnded(1);
  float live_v1 = ads.computeVolts(raw1);

  Serial.print("{\"type\":\"telemetry\",\"live_a1\":");
  Serial.print(live_v1, 4);
  Serial.println("}");

  delay(200);
}

void executeStep(int s) {
  int pinA = 22 + s;
  int pinB = 29 + s;
  int pinM = 38 + s;
  int pinN = 45 + s;

  // Charge flying capacitor across M and N
  digitalWrite(PIN_CAP_POS, HIGH);
  digitalWrite(PIN_CAP_NEG, HIGH);

  digitalWrite(pinA, LOW);
  digitalWrite(pinB, LOW);
  digitalWrite(pinM, LOW);
  digitalWrite(pinN, LOW);

  delay(TIME_SETTLE_AND_CHARGE_MS);

  // Transfer flying capacitor to ADC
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
  float resistance = (vFinal / (CURRENT_MA / 1000.0));

  digitalWrite(pinA, HIGH);
  digitalWrite(pinB, HIGH);
  digitalWrite(pinM, HIGH);
  digitalWrite(pinN, HIGH);
  digitalWrite(PIN_CAP_POS, HIGH);
  digitalWrite(PIN_CAP_NEG, HIGH);
  delay(15);

  Serial.print("{\"type\":\"step\",\"step\":");
  Serial.print(s + 1);
  Serial.print(",\"vmv\":");
  Serial.print(v_mV, 2);
  Serial.print(",\"r\":");
  Serial.print(resistance, 1);
  Serial.println("}");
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
}
