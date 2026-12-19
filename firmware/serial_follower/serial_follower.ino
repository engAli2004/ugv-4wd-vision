// ============================================================
// UGV Serial Follower — ESP32 firmware
// Receives "S<speed>\n" over USB serial (speed: -170 .. 170)
// and drives a 4WD skid-steer chassis via 2x L298N (one per side).
//
// Safety: a watchdog stops all motors if no command arrives
// within WATCHDOG_MS (vision process crashed / cable pulled).
// A slew-rate limiter smooths speed steps to protect drivers
// and battery from current spikes.
// ============================================================

// --- Pin map (both L298N channels bridged per side) ---
const int L_EN = 25;  // left  L298N ENA+ENB (PWM)
const int L_A  = 26;  // left  IN1+IN3
const int L_B  = 27;  // left  IN2+IN4
const int R_EN = 33;  // right L298N ENA+ENB (PWM)
const int R_A  = 32;  // right IN1+IN3
const int R_B  = 13;  // right IN2+IN4

const int MAX_SPEED = 170;              // PWM cap (0..255)
const unsigned long WATCHDOG_MS = 300;  // raise to 1000 for low-FPS vision (e.g. Pi)
const int SLEW_STEP = 4;                // max PWM change per loop tick
const int LOOP_MS   = 4;                // control loop period

int targetSpeed  = 0;   // last commanded speed
int currentSpeed = 0;   // slew-limited output
unsigned long lastCmd = 0;
String rxBuf = "";

void applySide(int pinA, int pinB, int pinEN, int s) {
  if (s > 0)      { digitalWrite(pinA, HIGH); digitalWrite(pinB, LOW);  }
  else if (s < 0) { digitalWrite(pinA, LOW);  digitalWrite(pinB, HIGH); }
  else            { digitalWrite(pinA, LOW);  digitalWrite(pinB, LOW);  }
  ledcWrite(pinEN, abs(s));
}

void stopAll() {
  targetSpeed = 0;
  currentSpeed = 0;
  applySide(L_A, L_B, L_EN, 0);
  applySide(R_A, R_B, R_EN, 0);
}

void setup() {
  Serial.begin(115200);
  pinMode(L_A, OUTPUT); pinMode(L_B, OUTPUT);
  pinMode(R_A, OUTPUT); pinMode(R_B, OUTPUT);
  ledcAttach(L_EN, 1000, 8);   // 1 kHz, 8-bit
  ledcAttach(R_EN, 1000, 8);
  stopAll();
  lastCmd = millis();
}

void loop() {
  // --- 1. Parse incoming commands: "S<speed>\n" ---
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      if (rxBuf.startsWith("S")) {
        int v = rxBuf.substring(1).toInt();
        targetSpeed = constrain(v, -MAX_SPEED, MAX_SPEED);
        lastCmd = millis();
      }
      rxBuf = "";
    } else if (rxBuf.length() < 15) {
      rxBuf += c;
    }
  }

  // --- 2. Watchdog: stop if the vision stream went silent ---
  if (millis() - lastCmd > WATCHDOG_MS) {
    targetSpeed = 0;
  }

  // --- 3. Slew-rate limiting toward target ---
  if (currentSpeed < targetSpeed) currentSpeed = min(currentSpeed + SLEW_STEP, targetSpeed);
  if (currentSpeed > targetSpeed) currentSpeed = max(currentSpeed - SLEW_STEP, targetSpeed);

  // --- 4. Apply (both sides same speed: forward/backward following) ---
  applySide(L_A, L_B, L_EN, currentSpeed);
  applySide(R_A, R_B, R_EN, currentSpeed);

  delay(LOOP_MS);
}
