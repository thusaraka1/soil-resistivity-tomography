// 10-Electrode Wenner Array Manual Bench & Noise Test (Active-LOW relays D22-D53)

#define RELAY_OFF HIGH
#define RELAY_ON  LOW

const int TOTAL_PINS = 32;
const int FIRST_PIN  = 22;
const int LAST_PIN   = 53;

// Wenner 12-Step Configuration Table
struct WennerStep {
  uint8_t stepNum;
  uint8_t a;
  uint8_t rodA; uint8_t pinA;
  uint8_t rodB; uint8_t pinB;
  uint8_t rodM; uint8_t pinM;
  uint8_t rodN; uint8_t pinN;
};

const WennerStep steps[12] = {
  // a=1 (Steps 1 to 7)
  { 1, 1, 1, 22,  4, 29,  2, 38,  3, 45},
  { 2, 1, 2, 23,  5, 30,  3, 39,  4, 46},
  { 3, 1, 3, 24,  6, 31,  4, 40,  5, 47},
  { 4, 1, 4, 25,  7, 32,  5, 41,  6, 48},
  { 5, 1, 5, 26,  8, 33,  6, 42,  7, 49},
  { 6, 1, 6, 27,  9, 34,  7, 43,  8, 50},
  { 7, 1, 7, 28, 10, 35,  8, 44,  9, 51},
  // a=2 (Steps 8 to 11)
  { 8, 2, 1, 22,  7, 32,  3, 39,  5, 47},
  { 9, 2, 2, 23,  8, 33,  4, 40,  6, 48},
  {10, 2, 3, 24,  9, 34,  5, 41,  7, 49},
  {11, 2, 4, 25, 10, 35,  6, 42,  8, 50},
  // a=3 (Step 12)
  {12, 3, 1, 22, 10, 35,  4, 40,  7, 49}
};

void setAllRelaysOff() {
  for (int pin = FIRST_PIN; pin <= LAST_PIN; pin++) {
    digitalWrite(pin, RELAY_OFF);
  }
}

void setup() {
  for (int pin = FIRST_PIN; pin <= LAST_PIN; pin++) {
    digitalWrite(pin, RELAY_OFF);
    pinMode(pin, OUTPUT);
  }

  Serial.begin(115200);
  while (!Serial) { ; }
  Serial.println(F("SYSTEM_READY: All 32 relays OFF (HIGH)"));
}

void activateStep(int stepIndex) {
  if (stepIndex < 0 || stepIndex >= 12) return;

  // Break-Before-Make delay to prevent cross-bus shorts
  setAllRelaysOff();
  delay(30); 

  WennerStep s = steps[stepIndex];
  digitalWrite(s.pinA, RELAY_ON);
  digitalWrite(s.pinB, RELAY_ON);
  digitalWrite(s.pinM, RELAY_ON);
  digitalWrite(s.pinN, RELAY_ON);

  Serial.print(F("ACTIVE_STEP:"));
  Serial.print(s.stepNum);
  Serial.print(F("|A=")); Serial.print(s.rodA); Serial.print(F("(D")); Serial.print(s.pinA); Serial.print(F(")"));
  Serial.print(F("|B=")); Serial.print(s.rodB); Serial.print(F("(D")); Serial.print(s.pinB); Serial.print(F(")"));
  Serial.print(F("|M=")); Serial.print(s.rodM); Serial.print(F("(D")); Serial.print(s.pinM); Serial.print(F(")"));
  Serial.print(F("|N=")); Serial.print(s.rodN); Serial.print(F("(D")); Serial.print(s.pinN); Serial.println(F(")"));
}

void loop() {
  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();

    if (cmd.startsWith("STEP ")) {
      int s = cmd.substring(5).toInt();
      if (s >= 1 && s <= 12) {
        activateStep(s - 1);
      }
    } else if (cmd == "ALL_OFF") {
      setAllRelaysOff();
      Serial.println(F("STATUS: ALL_OFF"));
    }
  }
}
