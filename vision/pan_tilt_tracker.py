"""Pan-tilt person tracker — incremental P-control on the pixel error.

YOLOv8n detects the person; the bounding-box offset from the frame
center drives incremental servo updates:

    pan  <- pan  - KP_PAN  * e_x
    tilt <- tilt + KP_TILT * e_y

Because the servo integrates the error, P-control on the increment
converges smoothly (tune KP: too high = overshoot/jitter, tuned =
smooth lock — see the tuning video).

Pairs with firmware/pan_tilt (protocol "P<angle>\\n" / "T<angle>\\n").
"""

import time

import cv2
import serial
from ultralytics import YOLO

PORT = "COM6"
BAUD = 115200

KP_PAN = 25.0      # degrees per unit normalized error, per frame
KP_TILT = 18.0
DEADBAND = 0.03    # normalized; no correction inside this zone
CONF = 0.5
CAMERA_INDEX = 0


def open_serial() -> serial.Serial:
    esp = serial.Serial()
    esp.port = PORT
    esp.baudrate = BAUD
    esp.dtr = False   # do not reset the ESP32 on connect
    esp.rts = False
    esp.open()
    time.sleep(2.0)
    return esp


def main() -> None:
    esp = open_serial()
    model = YOLO("yolov8n.pt")
    cap = cv2.VideoCapture(CAMERA_INDEX)

    pan, tilt = 90.0, 90.0   # start centered

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            h, w = frame.shape[:2]

            results = model(frame, classes=[0], conf=CONF, verbose=False)
            boxes = results[0].boxes

            if len(boxes) > 0:
                def area(b):
                    x1, y1, x2, y2 = b.xyxy[0]
                    return float((x2 - x1) * (y2 - y1))

                best = max(boxes, key=area)
                x1, y1, x2, y2 = (float(v) for v in best.xyxy[0])

                e_x = (x1 + x2) / 2.0 / w - 0.5
                e_y = (y1 + y2) / 2.0 / h - 0.5

                if abs(e_x) > DEADBAND:
                    pan -= KP_PAN * e_x       # flip sign if it runs away
                if abs(e_y) > DEADBAND:
                    tilt += KP_TILT * e_y     # flip sign if it runs away

                pan = max(0.0, min(180.0, pan))
                tilt = max(0.0, min(180.0, tilt))

                esp.write(f"P{int(pan)}\n".encode())
                esp.write(f"T{int(tilt)}\n".encode())

                cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)),
                              (0, 255, 0), 2)
                cv2.putText(frame,
                            f"ex={e_x:+.3f} ey={e_y:+.3f} pan={pan:.0f} tilt={tilt:.0f}",
                            (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                            (0, 255, 255), 2)

            cv2.drawMarker(frame, (w // 2, h // 2), (255, 0, 0),
                           cv2.MARKER_CROSS, 20, 1)
            cv2.imshow("UGV pan-tilt tracker", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    finally:
        esp.close()
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
