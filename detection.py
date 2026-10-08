# drone.py
import cv2
from ultralytics import YOLO

MODEL_PATH = "yolov8n-drone.pt"

print("Loading YOLO model (drone.py)...")
model = YOLO(MODEL_PATH)
print("Model loaded (drone.py)")


def detect_drone(frame, conf_threshold=0.3):
    """
    Takes a frame and returns:
    - list of bounding boxes [(x1,y1,x2,y2,confidence), ...]
    """

    results = model.predict(frame, conf=conf_threshold, verbose=False)

    detections = []

    for r in results:
        if r.boxes is None:
            continue

        for box in r.boxes:
            x1, y1, x2, y2 = map(int, box.xyxy[0])
            conf = float(box.conf[0])
            detections.append((x1, y1, x2, y2, conf))

    return detections