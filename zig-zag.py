from djitellopy import Tello
from pynput import keyboard
import threading
import time

# Global safety flag
emergency_stop = False


def on_press(key):
    global emergency_stop
    try:
        if key.char == 'q':
            print("\nEMERGENCY STOP TRIGGERED")
            emergency_stop = True
    except:
        pass


def start_keyboard_listener():
    listener = keyboard.Listener(on_press=on_press)
    listener.daemon = True
    listener.start()


def main():
    global emergency_stop

    tello = Tello()
    tello.connect()
    print(f"Battery: {tello.get_battery()}%")

    start_keyboard_listener()

    tello.takeoff()
    time.sleep(2)

    print("Starting Zig-Zag (Press 'q' to land immediately)")

    forward_speed = 60
    lateral_speed = 60
    segment_time = 1.5
    repetitions = 20

    direction = 1

    try:
        for _ in range(repetitions):

            if emergency_stop:
                break

            start = time.time()

            while time.time() - start < segment_time:

                if emergency_stop:
                    break

                tello.send_rc_control(
                    direction * lateral_speed,
                    forward_speed,
                    0,
                    0
                )

                time.sleep(0.05)

            direction *= -1

    except Exception as e:
        print("Error:", e)

    finally:
        print("Landing...")
        tello.send_rc_control(0, 0, 0, 0)
        time.sleep(0.5)
        tello.land()
        tello.end()
        print("Drone safely landed.")


if __name__ == "__main__":
    main()
