
import cv2
import numpy as np
import time
import math
import matplotlib.pyplot as plt
from ultralytics import YOLO
from collections import deque

model = YOLO("/home/prakhargupta/Desktop/Research/Tello paths/yolov8m-drone.pt")

class PID:
    def __init__(self, kp, ki, kd, limit=50, window_size=100):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.limit = limit
        self.prev_error = 0
        self.error_buffer = deque(maxlen=window_size)
        self.dt_buffer = deque(maxlen=window_size)

    def update(self, error, dt):
        self.error_buffer.append(error)
        self.dt_buffer.append(dt)
        integral = sum(e*d for e, d in zip(self.error_buffer, self.dt_buffer))
        derivative = (error - self.prev_error)/dt if dt > 0 else 0
        self.prev_error = error
        output = self.kp*error + self.ki*integral + self.kd*derivative
        return np.clip(output, -self.limit, self.limit)

def estimate_depth(focal_length, real_width, pixel_width):
    if pixel_width <= 0:
        return None
    return (focal_length * real_width) / pixel_width

def main():

    VIDEO_PATH = "/home/prakhargupta/Desktop/Research/VID-20260203-WA0060.mp4"  # <-- CHANGE THIS
    cap = cv2.VideoCapture(VIDEO_PATH)

    REAL_WIDTH = 0.098
    FOCAL_LENGTH = 466
    DESIRED_DISTANCE = 2.0

    FRAME_CENTER_X = 240
    FRAME_CENTER_Y = 180

    forward_errors = []
    lateral_errors = []
    vertical_errors = []
    time_axis = []

    start_time = time.time()

    print("Offline tester with error plotting running...")

    while cap.isOpened():

        ret, frame = cap.read()
        if not ret:
            break

        frame = cv2.resize(frame, (480, 360))

        results = model(frame, verbose=False)

        if len(results[0].boxes) > 0:

            boxes = results[0].boxes
            best_box = max(boxes, key=lambda b: float(b.conf))

            if float(best_box.conf) > 0.5:

                x1, y1, x2, y2 = best_box.xyxy[0].cpu().numpy()
                x1, y1, x2, y2 = int(x1), int(y1), int(x2), int(y2)

                w = x2 - x1
                u = x1 + w // 2
                v = y1 + (y2 - y1) // 2

                Z = estimate_depth(FOCAL_LENGTH, REAL_WIDTH, w)

                if Z is not None:

                    Xc = Z * (u - FRAME_CENTER_X) / FOCAL_LENGTH
                    Yc = Z * (v - FRAME_CENTER_Y) / FOCAL_LENGTH
                    Zc = Z

                    roll = 0.0
                    pitch = 0.0

                    Rx = np.array([
                        [1, 0, 0],
                        [0, math.cos(roll), -math.sin(roll)],
                        [0, math.sin(roll),  math.cos(roll)]
                    ])

                    Ry = np.array([
                        [ math.cos(pitch), 0, math.sin(pitch)],
                        [0, 1, 0],
                        [-math.sin(pitch), 0, math.cos(pitch)]
                    ])

                    R = Rx @ Ry

                    camera_vec = np.array([Xc, Yc, Zc])
                    Xd, Yd, Zd = R @ camera_vec

                    error_forward = Xd - DESIRED_DISTANCE
                    error_lateral = Yd
                    error_vertical = Zd

                    forward_errors.append(error_forward)
                    lateral_errors.append(error_lateral)
                    vertical_errors.append(error_vertical)
                    time_axis.append(time.time() - start_time)

        cv2.imshow("Offline Test", frame)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()

    # Forward error plot
    plt.figure()
    plt.plot(time_axis, forward_errors)
    plt.title("Forward Error vs Time")
    plt.xlabel("Time (s)")
    plt.ylabel("Forward Error (m)")
    plt.grid(True)
    plt.show()

    # Lateral error plot
    plt.figure()
    plt.plot(time_axis, lateral_errors)
    plt.title("Lateral Error vs Time")
    plt.xlabel("Time (s)")
    plt.ylabel("Lateral Error (m)")
    plt.grid(True)
    plt.show()

    # Vertical error plot
    plt.figure()
    plt.plot(time_axis, vertical_errors)
    plt.title("Vertical Error vs Time")
    plt.xlabel("Time (s)")
    plt.ylabel("Vertical Error (m)")
    plt.grid(True)
    plt.show()

if __name__ == "__main__":
    main()
