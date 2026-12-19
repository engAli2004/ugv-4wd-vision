// ============================================================
// UGV Driver Bench Test — ESP32 firmware
// Validates wiring of both L298N drivers, one side at a time:
// left forward -> left reverse -> right forward -> right reverse.
// Run with wheels OFF the ground. Watch the serial monitor and
// confirm every phase produces the printed motion.
// ============================================================

const int L_EN = 25, L_A = 26, L_B = 27;   // left  L298N (channels bridged)
const int R_EN = 33, R_A = 32, R_B = 13;   // right L298N (channels bridged)

const int TEST_PWM  = 150;   // moderate speed for bench testing
const int RUN_MS    = 2000;  // per phase
const int PAUSE_MS  = 1000;  // between phases

void applySide(int pinA, int pinB, int pinEN, int s) {
  if (s > 0)      { digitalWrite(pinA, HIGH); digitalWrite(pinB, LOW);  }
  else if (s < 0) { digitalWrite(pinA, LOW);  digitalWrite(pinB, HIGH); }
  else            { digitalWrite(pinA, LOW);  digitalWrite(pinB, LOW);  }
  ledcWrite(pinEN, abs(s));
}

void stopAll() {
  applySide(L_A, L_B, L_EN, 0);
  applySide(R_A, R_B, R_EN, 0);
}

void phase(const char* name, int leftS, int rightS) {
  Serial.println(name);
  applySide(L_A, L_B, L_EN, leftS);
  applySide(R_A, R_B, R_EN, rightS);
  delay(RUN_MS);
  stopAll();
  delay(PAUSE_MS);
}

void setup() {
  Serial.begin(115200);
  pinMode(L_A, OUTPUT); pinMode(L_B, OUTPUT);
  pinMode(R_A, OUTPUT); pinMode(R_B, OUTPUT);
  ledcAttach(L_EN, 1000, 8);
  ledcAttach(R_EN, 1000, 8);
  stopAll();
  delay(2000);
}

void loop() {
  phase("LEFT  side FORWARD  (both left wheels forward)",  TEST_PWM, 0);
  phase("LEFT  side REVERSE  (both left wheels backward)", -TEST_PWM, 0);
  phase("RIGHT side FORWARD  (both right wheels forward)",  0, TEST_PWM);
  phase("RIGHT side REVERSE  (both right wheels backward)", 0, -TEST_PWM);
  Serial.println("--- cycle complete, repeating in 3 s ---");
  delay(3000);
}
