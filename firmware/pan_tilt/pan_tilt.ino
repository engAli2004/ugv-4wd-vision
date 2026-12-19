// ============================================================
// UGV Pan-Tilt — ESP32 firmware
// Receives absolute servo angles over serial:
//   "P<angle>\n"  pan  servo, 0..180
//   "T<angle>\n"  tilt servo, 0..180
// The tracking intelligence (incremental P-control on the
// pixel error) lives in vision/pan_tilt_tracker.py.
//
// POWER: MG996R servos stall at ~2.5 A each. Power them from a
// dedicated 5-6 V supply, NEVER from the ESP32's 5 V rail.
// Common ground between servo supply and ESP32 is mandatory.
// ============================================================

#include <ESP32Servo.h>

const int PAN_PIN  = 18;
const int TILT_PIN = 19;

Servo panServo, tiltServo;
String rxBuf = "";

void setup() {
  Serial.begin(115200);
  panServo.setPeriodHertz(50);
  tiltServo.setPeriodHertz(50);
  panServo.attach(PAN_PIN, 500, 2400);
  tiltServo.attach(TILT_PIN, 500, 2400);
  panServo.write(90);   // center on boot
  tiltServo.write(90);
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      if (rxBuf.length() > 1) {
        int angle = constrain(rxBuf.substring(1).toInt(), 0, 180);
        if (rxBuf.startsWith("P")) panServo.write(angle);
        if (rxBuf.startsWith("T")) tiltServo.write(angle);
      }
      rxBuf = "";
    } else if (rxBuf.length() < 10) {
      rxBuf += c;
    }
  }
}
