# Drone-Chasing Drone

Two DJI Tellos: a **leader** flies scripted trajectories while a **chaser** finds it with a YOLOv8 drone detector and follows it using only its onboard camera.

<p align="center">
  <img src="assets/detect.gif" width="480" alt="YOLOv8 detector boxing a drone in flight outdoors">
</p>

## How the chaser works

```mermaid
flowchart LR
    cam[Tello camera] --> yolo[YOLOv8 drone detector<br>every 4th frame]
    yolo -->|conf > 0.5| csrt[CSRT tracker<br>between detections]
    csrt --> kf[Kalman filter<br>box center]
    csrt --> depth[Distance from<br>box width]
    kf --> pid[PID: yaw, vertical,<br>forward]
    depth --> pid
    pid --> rc[send_rc_control]
```

- **Detection:** YOLOv8 runs at 320 px on every 4th frame. The most confident box above 0.5 re-initializes the tracker.
- **Tracking:** an OpenCV CSRT tracker follows the box between detections, and a constant-velocity Kalman filter smooths its center.
- **Distance:** a pinhole-camera estimate from the box width, assuming a 0.2 m wide drone and a 466 px focal length.
- **Control:** three PID loops: yaw from horizontal error, altitude from vertical error (aimed 30 px below center so the chaser stays slightly above the leader), and forward/back holding 1.0 m with a ±0.35 m deadband.
- **Safety:** press `q` in the video window to stop and land.

## Leader trajectories

Each script flies the leader Tello along one path with `send_rc_control`. Press `q` at any time for an emergency stop.

| Script | Path |
| --- | --- |
| `straight.py` | Straight line forward |
| `zig-zag.py` | Repeated zig-zag |
| `figure-8.py` | Horizontal figure-8 |
| `spiral.py` | Expanding spiral |
| `helix.py` | Climbing helix |
| `random-walk.py` | Random walk |

## Testing without flying

| Script | What it does |
| --- | --- |
| `test-stream.py` | Checks the Tello connection and video stream |
| `chase_without_flight.py` | Runs detection, tracking, and control on the live stream without sending flight commands |
| `offline_chaser_test.py` | Runs the pipeline on a recorded video and plots forward alignment error over time |
| `offline_bodyframe_yaw_tester_with_plot.py` | Plots forward, lateral, and vertical tracking error in the drone's body frame from a recorded video |
| `detection.py` | The `detect_drone()` helper used by the offline test |

Set `VIDEO_PATH` in the offline scripts to your own recording.

## Running

```bash
pip install djitellopy ultralytics opencv-contrib-python numpy matplotlib pynput

python test-stream.py        # connect to the chaser's Wi-Fi first
python chaser-drone.py       # takes off and follows; press q to land
python figure-8.py           # on the leader Tello
```

Each Tello creates its own Wi-Fi network, so the leader and chaser scripts run from separate machines or network interfaces.

## Model

`yolov8n-drone.pt` is a YOLOv8n drone detector, and all scripts load it from the repository root. The flights were originally run with a larger YOLOv8m variant, which isn't included because of its size.
