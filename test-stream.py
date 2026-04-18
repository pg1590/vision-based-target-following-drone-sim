from djitellopy import Tello
import cv2
import time

tello = Tello()
tello.connect()

print("Battery:", tello.get_battery())

tello.streamoff()
time.sleep(1)
tello.streamon()
time.sleep(1)

frame_reader = tello.get_frame_read()

print("Trying to display frames...")

while True:
    frame = frame_reader.frame
    if frame is not None:
        cv2.imshow("Stream Test", frame)

    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

tello.streamoff()
tello.end()
cv2.destroyAllWindows()