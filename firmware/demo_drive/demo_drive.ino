// ============================================================
// UGV Demo Drive — ESP32 firmware
// Choreographed open-loop routine used in the mobility demo
// video: launch, brake, reverse, S-curve (snake), arc turns.
// All transitions are slew-limited to avoid current spikes
// (brownout protection learned the hard way — see README).
// ============================================================

const int L_EN = 25, L_A = 26, L_B = 27;
const int R_EN = 33, R_A = 32, R_B = 13;

const int FULL  = 170;   // straight-line launch speed
const int FAST  = 150;   // cruise
const int SNAKE = 110;   // inner-side speed during S-curves
const int SLEW_STEP = 4; // PWM counts per tick
const int LOOP_MS   = 4;

int curL = 0, curR = 0;   // slew-limited current outputs

void applySide(int pinA, int pinB, int pinEN, int s) {
  if (s > 0)      { digitalWrite(pinA, HIGH); digitalWrite(pinB, LOW);  }
  else if (s < 0) { digitalWrite(pinA, LOW);  digitalWrite(pinB, HIGH); }
  else            { digitalWrite(pinA, LOW);  digitalWrite(pinB, LOW);  }
  ledcWrite(pinEN, abs(s));
}

// Move toward (targetL, targetR) with slew limiting, hold for holdMs.
void driveTo(int targetL, int targetR, unsigned long holdMs) {
  unsigned long t0 = millis();
  while (true) {
    if (curL < targetL) curL = min(curL + SLEW_STEP, targetL);
    if (curL > targetL) curL = max(curL - SLEW_STEP, targetL);
    if (curR < targetR) curR = min(curR + SLEW_STEP, targetR);
    if (curR > targetR) curR = max(curR - SLEW_STEP, targetR);
    applySide(L_A, L_B, L_EN, curL);
    applySide(R_A, R_B, R_EN, curR);
    bool settled = (curL == targetL) && (curR == targetR);
    if (settled && millis() - t0 >= holdMs) return;
    delay(LOOP_MS);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(L_A, OUTPUT); pinMode(L_B, OUTPUT);
  pinMode(R_A, OUTPUT); pinMode(R_B, OUTPUT);
  ledcAttach(L_EN, 1000, 8);
  ledcAttach(R_EN, 1000, 8);
  driveTo(0, 0, 0);
  delay(3000); // time to place the robot and step back
}

void loop() {
  // 1. Launch forward
  driveTo(FULL, FULL, 1500);
  driveTo(0, 0, 600);

  // 2. Reverse
  driveTo(-FULL, -FULL, 1200);
  driveTo(0, 0, 600);

  // 3. Snake: S-curves by alternating the slower side
  driveTo(FAST, SNAKE, 900);
  driveTo(SNAKE, FAST, 900);
  driveTo(FAST, SNAKE, 900);
  driveTo(SNAKE, FAST, 900);
  driveTo(0, 0, 600);

  // 4. Wide arc turn (skid-steer friendly: arc, not pivot)
  driveTo(FULL, SNAKE, 1800);
  driveTo(0, 0, 600);

  // 5. Return arc the other way
  driveTo(SNAKE, FULL, 1800);
  driveTo(0, 0, 3000);
}
