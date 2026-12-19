// ============================================================
// UGV Encoder PID — ESP32 firmware (reference implementation)
// Closed-loop wheel-speed control: the motor encoders feed
// measured speed back to a per-side PID loop that regulates PWM
// to hold the commanded speed regardless of load (floor
// friction, battery sag).
//
// NOTE: adjust ENC pins, PULSES_PER_REV, and gains to your
// build, then replace this reference with your tuned version.
// Encoder outputs are 3.3 V logic-safe on these motors' open-
// collector/hall outputs — verify yours before wiring to ESP32.
// ============================================================

const int L_EN = 25, L_A = 26, L_B = 27;
const int R_EN = 33, R_A = 32, R_B = 13;

const int ENC_L = 34;  // left encoder channel A (input-only pin)
const int ENC_R = 35;  // right encoder channel A (input-only pin)

// Pulses per wheel revolution = encoder PPR x gear ratio.
// ADJUST to your motor datasheet.
const float PULSES_PER_REV = 330.0;

const unsigned long SAMPLE_MS = 100;  // speed measurement window

// --- PID gains (tune on hardware: Kp first, then Ki, Kd last) ---
float Kp = 0.8, Ki = 2.0, Kd = 0.0;

volatile long countL = 0, countR = 0;
void IRAM_ATTR isrL() { countL++; }
void IRAM_ATTR isrR() { countR++; }

float targetRpmL = 0, targetRpmR = 0;   // commanded wheel speeds
float integL = 0, integR = 0;
float prevErrL = 0, prevErrR = 0;
float outL = 0, outR = 0;               // PWM outputs (signed)
int dirL = 1, dirR = 1;                 // commanded direction
unsigned long lastSample = 0;
String rxBuf = "";

void applySide(int pinA, int pinB, int pinEN, float s) {
  int pwm = constrain((int)fabs(s), 0, 255);
  if (s > 0)      { digitalWrite(pinA, HIGH); digitalWrite(pinB, LOW);  }
  else if (s < 0) { digitalWrite(pinA, LOW);  digitalWrite(pinB, HIGH); }
  else            { digitalWrite(pinA, LOW);  digitalWrite(pinB, LOW);  }
  ledcWrite(pinEN, pwm);
}

void setup() {
  Serial.begin(115200);
  pinMode(L_A, OUTPUT); pinMode(L_B, OUTPUT);
  pinMode(R_A, OUTPUT); pinMode(R_B, OUTPUT);
  pinMode(ENC_L, INPUT); pinMode(ENC_R, INPUT);
  ledcAttach(L_EN, 1000, 8);
  ledcAttach(R_EN, 1000, 8);
  attachInterrupt(digitalPinToInterrupt(ENC_L), isrL, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_R), isrR, RISING);
  lastSample = millis();
  Serial.println("Encoder PID ready. Command: V<left_rpm> <right_rpm>");
}

void loop() {
  // --- Command parsing: "V<left_rpm> <right_rpm>\n" (signed) ---
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      if (rxBuf.startsWith("V")) {
        int sp = rxBuf.indexOf(' ');
        if (sp > 0) {
          targetRpmL = rxBuf.substring(1, sp).toFloat();
          targetRpmR = rxBuf.substring(sp + 1).toFloat();
          dirL = (targetRpmL >= 0) ? 1 : -1;
          dirR = (targetRpmR >= 0) ? 1 : -1;
        }
      }
      rxBuf = "";
    } else if (rxBuf.length() < 24) {
      rxBuf += c;
    }
  }

  // --- PID update every SAMPLE_MS ---
  unsigned long now = millis();
  if (now - lastSample >= SAMPLE_MS) {
    float dt = (now - lastSample) / 1000.0;
    lastSample = now;

    noInterrupts();
    long cL = countL; countL = 0;
    long cR = countR; countR = 0;
    interrupts();

    // measured wheel speed (rpm), sign taken from commanded direction
    float rpmL = (cL / PULSES_PER_REV) / dt * 60.0 * dirL;
    float rpmR = (cR / PULSES_PER_REV) / dt * 60.0 * dirR;

    float errL = targetRpmL - rpmL;
    float errR = targetRpmR - rpmR;

    integL += errL * dt;  integR += errR * dt;
    // anti-windup clamp
    integL = constrain(integL, -200, 200);
    integR = constrain(integR, -200, 200);

    float dL = (errL - prevErrL) / dt;
    float dR = (errR - prevErrR) / dt;
    prevErrL = errL;  prevErrR = errR;

    outL = Kp * errL + Ki * integL + Kd * dL;
    outR = Kp * errR + Ki * integR + Kd * dR;
    outL = constrain(outL, -255, 255);
    outR = constrain(outR, -255, 255);

    if (targetRpmL == 0) { outL = 0; integL = 0; }
    if (targetRpmR == 0) { outR = 0; integR = 0; }

    applySide(L_A, L_B, L_EN, outL);
    applySide(R_A, R_B, R_EN, outR);

    // CSV telemetry for step-response plots: t,targetL,rpmL,targetR,rpmR
    Serial.print(now); Serial.print(',');
    Serial.print(targetRpmL); Serial.print(',');
    Serial.print(rpmL); Serial.print(',');
    Serial.print(targetRpmR); Serial.print(',');
    Serial.println(rpmR);
  }
}
