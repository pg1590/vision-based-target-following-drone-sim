
import matplotlib
import cv2
import numpy as np
import time
import math
from collections import deque
from detection import detect_drone

# Use non-GUI plotting backend to avoid Qt/X11 dependency crashes.
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# ---------------- PID CLASS ----------------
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


# ---------------- DEPTH ----------------
def estimate_depth(focal_length, real_width, pixel_width):
    if pixel_width <= 0:
        return None
    return (focal_length * real_width) / pixel_width


# ---------------- MAIN ----------------
def main():

    VIDEO_PATH = "/home/prakhargupta/Desktop/Research/VID-20260203-WA0060.mp4"   # <-- CHANGE THIS
    cap = cv2.VideoCapture(VIDEO_PATH)
    if not cap.isOpened():
        print(f"Error: could not open video file: {VIDEO_PATH}")
        return

    REAL_WIDTH = 0.098
    FOCAL_LENGTH = 466
    DESIRED_DISTANCE = 2.0

    FRAME_CENTER_X = 240
    FRAME_CENTER_Y = 180

    # Store alignment errors
    error_x_list = []   # forward alignment error (meters)
    error_z_list = []   # vertical alignment error (meters)
    error_yaw_list = [] # lateral alignment error (meters)
    time_axis = []

    start_time = time.time()
    total_frames = 0
    frames_with_detections = 0
    accepted_samples = 0
    max_conf_seen = 0.0

    print("Offline alignment error plotting running...")
    print("Saving plots as PNG files (headless-safe mode).")

    while cap.isOpened():

        ret, frame = cap.read()
        if not ret:
            break
        total_frames += 1

        frame = cv2.resize(frame, (480, 360))

        detections = detect_drone(frame)

        if len(detections) > 0:
            frames_with_detections += 1

            best_box = max(detections, key=lambda x: x[4])
            x1, y1, x2, y2, conf = best_box
            max_conf_seen = max(max_conf_seen, conf)

            if conf > 0.5:

                w = x2 - x1
                u = x1 + w // 2
                v = y1 + (y2 - y1) // 2

                Z = estimate_depth(FOCAL_LENGTH, REAL_WIDTH, w)

                if Z is not None:

                    # Camera frame
                    Xc = Z * (u - FRAME_CENTER_X) / FOCAL_LENGTH
                    Yc = Z * (v - FRAME_CENTER_Y) / FOCAL_LENGTH
                    Zc = Z

                    # Zero roll/pitch for offline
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

                    # Body frame alignment errors
                    # Assuming body axes: forward=Z, lateral=X, vertical=Y
                    error_forward = Zd - DESIRED_DISTANCE
                    error_lateral = Xd
                    error_vertical = Yd

                    error_x_list.append(error_forward)
                    error_z_list.append(error_vertical)
                    error_yaw_list.append(error_lateral)
                    time_axis.append(time.time() - start_time)
                    accepted_samples += 1

        # cv2.imshow("Offline Alignment Test", frame)

        # if cv2.waitKey(1) & 0xFF == ord('q'):
        #     break
        pass

    cap.release()
    print(f"Frames processed: {total_frames}")
    print(f"Frames with detections: {frames_with_detections}")
    print(f"Samples plotted (conf > 0.5): {accepted_samples}")
    print(f"Max confidence seen: {max_conf_seen:.3f}")
    if accepted_samples == 0:
        print("No samples to plot. Try lowering confidence threshold or checking the video path/content.")

    # ---- Plot Forward Alignment Error ----
    plt.figure()
    plt.plot(time_axis, error_x_list)
    plt.title("Forward Alignment Error vs Time")
    plt.xlabel("Time (s)")
    plt.ylabel("Forward Error (m)")
    plt.grid(True)
    if not time_axis:
        plt.text(0.5, 0.5, "No data points", ha="center", va="center", transform=plt.gca().transAxes)
    plt.savefig("forward_alignment_error.png", dpi=150, bbox_inches="tight")
    plt.close()

    # ---- Plot Vertical Alignment Error ----
    plt.figure()
    plt.plot(time_axis, error_z_list)
    plt.title("Vertical Alignment Error vs Time")
    plt.xlabel("Time (s)")
    plt.ylabel("Vertical Error (m)")
    plt.grid(True)
    if not time_axis:
        plt.text(0.5, 0.5, "No data points", ha="center", va="center", transform=plt.gca().transAxes)
    plt.savefig("vertical_alignment_error.png", dpi=150, bbox_inches="tight")
    plt.close()

    # ---- Plot Yaw Alignment Error ----
    plt.figure()
    plt.plot(time_axis, error_yaw_list)
    plt.title("Yaw (Lateral) Alignment Error vs Time")
    plt.xlabel("Time (s)")
    plt.ylabel("Lateral Error (m)")
    plt.grid(True)
    if not time_axis:
        plt.text(0.5, 0.5, "No data points", ha="center", va="center", transform=plt.gca().transAxes)
    plt.savefig("yaw_lateral_alignment_error.png", dpi=150, bbox_inches="tight")
    plt.close()


if __name__ == "__main__":
    main()
