"""Parallel person follower — laptop-side perception and control.

Camera faces sideways at a person walking a parallel line. YOLOv8n
detects the person; the normalized horizontal error of the bounding-box
center drives a P-controller whose output is streamed to the ESP32 as
"S<speed>\\n" commands (firmware/serial_follower).

Every run writes run_log.csv (t, error, speed) — plot it with
analysis/plot_control_response.py to document the control response.

Usage:
  1. Flash firmware/serial_follower to the ESP32.
  2. Close the Arduino Serial Monitor (only one program may own the port).
  3. Set PORT below, then:  python parallel_follower.py
"""

import csv
import time

import cv2
import serial
from ultralytics import YOLO

# --- Serial ---
PORT = "COM6"          # Windows: COMx | Linux/Raspberry Pi: /dev/ttyUSB0
BAUD = 115200

# --- Control gains (tuned on hardware) ---
KP = 600               # flip the sign if the robot moves the wrong way;
                       # 400 if it oscillates, 800 if it lags
DEADBAND = 0.05        # normalized error; raise to 0.08 if hunting
MAX_SPEED = 170        # PWM cap, matches firmware
MIN_SPEED = 110        # static-friction floor: below this the motors stall

# --- Vision ---
CONF = 0.5             # detection confidence threshold
CAMERA_INDEX = 0
LOG_FILE = "run_log.csv"


def open_serial() -> serial.Serial:
    """Open the port without toggling DTR/RTS (would reset the ESP32)."""
    esp = serial.Serial()
    esp.port = PORT
    esp.baudrate = BAUD
    esp.dtr = False
    esp.rts = False
    esp.open()
    time.sleep(2.0)  # let the ESP32 settle
    return esp


def main() -> None:
    esp = open_serial()
    model = YOLO("yolov8n.pt")
    cap = cv2.VideoCapture(CAMERA_INDEX)

    log_f = open(LOG_FILE, "w", newline="")
    log = csv.writer(log_f)
    log.writerow(["t", "error", "speed"])
    t0 = time.time()

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            h, w = frame.shape[:2]

            # person class only (class 0)
            results = model(frame, classes=[0], conf=CONF, verbose=False)
            boxes = results[0].boxes

            error = 0.0
            speed = 0

            if len(boxes) > 0:
                # largest bounding box = closest person = the target
                def area(b):
                    x1, y1, x2, y2 = b.xyxy[0]
                    return float((x2 - x1) * (y2 - y1))

                best = max(boxes, key=area)
                x1, y1, x2, y2 = (float(v) for v in best.xyxy[0])

                x_center = (x1 + x2) / 2.0 / w   # normalized 0..1
                error = x_center - 0.5           # signed error from frame center

                if abs(error) > DEADBAND:
                    speed = int(KP * error)
                    speed = max(-MAX_SPEED, min(MAX_SPEED, speed))
                    if 0 < abs(speed) < MIN_SPEED:  # friction floor
                        speed = MIN_SPEED if speed > 0 else -MIN_SPEED

                cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)),
                              (0, 255, 0), 2)

            esp.write(f"S{speed}\n".encode())
            log.writerow([round(time.time() - t0, 3), round(error, 4), speed])

            cv2.putText(frame, f"err={error:+.3f}  spd={speed:+d}",
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                        (0, 255, 255), 2)
            cv2.line(frame, (w // 2, 0), (w // 2, h), (255, 0, 0), 1)
            cv2.imshow("UGV parallel follower", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    finally:
        # always leave the robot stopped
        try:
            esp.write(b"S0\n")
        except Exception:
            pass
        esp.close()
        cap.release()
        cv2.destroyAllWindows()
        log_f.close()


if __name__ == "__main__":
    main()
