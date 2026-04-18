import os
os.environ["ULTRALYTICS_OFFLINE"] = "True"
os.environ["QT_QPA_PLATFORM"] = "xcb"

from djitellopy import Tello
import cv2
import numpy as np
from ultralytics import YOLO
import time

MODEL_PATH = "/home/prakhargupta/Desktop/Research/Tello paths/yolov8m-drone.pt"
model = YOLO(MODEL_PATH)


def estimate_depth(focal_length, real_width, pixel_width):
    if pixel_width <= 0:
        return None
    return (focal_length * real_width) / pixel_width


def create_tracker():
    if int(cv2.__version__.split('.')[0]) >= 4:
        return cv2.TrackerCSRT_create()
    else:
        return cv2.legacy.TrackerCSRT_create()


def main():

    REAL_WIDTH = 0.17
    FOCAL_LENGTH = 466

    FRAME_W = 320
    FRAME_H = 240

    CENTER_X = FRAME_W // 2
    CENTER_Y = FRAME_H // 2

    # -------- Bigger display windows --------
    cv2.namedWindow("YOLO Detection", cv2.WINDOW_NORMAL)
    cv2.namedWindow("YOLO + Tracker", cv2.WINDOW_NORMAL)

    cv2.resizeWindow("YOLO Detection", 640, 480)
    cv2.resizeWindow("YOLO + Tracker", 640, 480)

    tello = Tello()

    try:

        tello.connect()
        print("Battery:", tello.get_battery())

        tello.streamoff()
        time.sleep(1)

        tello.streamon()
        time.sleep(2)

        frame_reader = tello.get_frame_read()

        print("Waiting for valid frame...")

        while True:
            frame = frame_reader.frame
            if frame is not None:
                break
            time.sleep(0.05)

        print("Stream locked. Vision test running.")

        tracker = None
        tracking = False
        last_box = None
        last_depth = None

        frame_count = 0

        while True:

            frame = frame_reader.frame

            if frame is None:
                continue

            frame = frame.copy()
            frame = cv2.resize(frame, (FRAME_W, FRAME_H))

            frame_count += 1

            # Separate frames for two views
            yolo_view = frame.copy()
            tracker_view = frame.copy()

            # ---------------- YOLO DETECTION ----------------
            if frame_count % 4 == 0:

                frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

                results = model(frame_rgb, imgsz=320, verbose=False)

                if results and len(results[0].boxes) > 0:

                    best_box = max(results[0].boxes, key=lambda b: float(b.conf))
                    conf = float(best_box.conf)

                    if conf > 0.5:

                        x1, y1, x2, y2 = map(int, best_box.xyxy[0])

                        # draw YOLO box
                        cv2.rectangle(yolo_view, (x1,y1), (x2,y2), (0,255,0), 2)
                        cv2.putText(yolo_view,
                                    f"Conf: {conf:.2f}",
                                    (x1, y1-10),
                                    cv2.FONT_HERSHEY_SIMPLEX,
                                    0.5,
                                    (0,255,0),
                                    1)

                        w = x2 - x1
                        h = y2 - y1

                        tracker = create_tracker()
                        tracker.init(frame, (x1, y1, w, h))

                        tracking = True
                        last_box = (x1, y1, w, h)

                        last_depth = estimate_depth(
                            FOCAL_LENGTH,
                            REAL_WIDTH,
                            w
                        )

            # ---------------- TRACKER UPDATE ----------------
            if tracking and tracker is not None:

                success, bbox = tracker.update(frame)

                if success:

                    x, y, w, h = map(int, bbox)
                    last_box = (x, y, w, h)

                    last_depth = estimate_depth(
                        FOCAL_LENGTH,
                        REAL_WIDTH,
                        w
                    )

                else:
                    tracking = False

            # ---------------- DRAW TRACKER VIEW ----------------
            if last_box is not None:

                x, y, w, h = last_box
                u = x + w // 2
                v = y + h // 2

                cv2.rectangle(tracker_view,
                              (x, y),
                              (x + w, y + h),
                              (0, 255, 0),
                              2)

                cv2.circle(tracker_view, (u, v), 4, (0,255,0), -1)

                error_x = u - CENTER_X
                error_y = v - CENTER_Y

                cv2.putText(tracker_view,
                            f"ErrX: {error_x}",
                            (10, 20),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.5,
                            (0,255,0),
                            1)

                cv2.putText(tracker_view,
                            f"ErrY: {error_y}",
                            (10, 40),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.5,
                            (0,255,0),
                            1)

                if last_depth:
                    cv2.putText(tracker_view,
                                f"Dist: {last_depth:.2f}m",
                                (10,60),
                                cv2.FONT_HERSHEY_SIMPLEX,
                                0.6,
                                (0,255,0),
                                2)

            # center marker
            cv2.circle(tracker_view, (CENTER_X, CENTER_Y), 4, (255,0,0), -1)

            # -------- SHOW WINDOWS --------
            cv2.imshow("YOLO Detection", yolo_view)
            cv2.imshow("YOLO + Tracker", tracker_view)

            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break

            time.sleep(0.01)

    finally:

        print("Closing stream...")
        print("Battery:", tello.get_battery())

        tello.streamoff()
        cv2.destroyAllWindows()
        tello.end()


if __name__ == "__main__":
    main()