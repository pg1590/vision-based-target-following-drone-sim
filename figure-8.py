from djitellopy import Tello
from pynput import keyboard
import time
import math
import threading

# Global emergency flag
emergency_stop = False


# ---------- SAFETY KEY LISTENER ----------
def on_press(key):
    global emergency_stop
    try:
        if key.char == 'q':
            print("\n[!] EMERGENCY STOP ACTIVATED")
            emergency_stop = True
    except:
        pass


def start_keyboard_listener():
    listener = keyboard.Listener(on_press=on_press)
    listener.daemon = True
    listener.start()


# ---------- MAIN FLIGHT ----------
def main():
    global emergency_stop

    tello = Tello()
    tello.connect()
    print(f"Battery: {tello.get_battery()}%")

    start_keyboard_listener()

    tello.takeoff()
    time.sleep(2)

    print("Starting Figure-8 trajectory (Press 'q' to land immediately)")

    # Figure-8 parameters
    A = 35          # size scaling
    omega = 0.8     # angular frequency
    duration = 25   # seconds total flight time

    start_time = time.time()

    try:
        while True:

            if emergency_stop:
                break

            t = time.time() - start_time
            if t > duration:
                break

            # Parametric velocity components
            vx = A * omega * math.cos(omega * t)
            vy = A * omega * math.cos(2 * omega * t)

            left_right = int(vx)
            forward_back = int(vy)

            # Clamp to safe RC range
            left_right = max(min(left_right, 50), -50)
            forward_back = max(min(forward_back, 50), -50)

            tello.send_rc_control(left_right, forward_back, 0, 0)

            time.sleep(0.05)  # 20 Hz loop

    except Exception as e:
        print("Error occurred:", e)

    finally:
        print("Landing...")
        tello.send_rc_control(0, 0, 0, 0)
        time.sleep(0.5)
        tello.land()
        tello.end()
        print("Drone safely landed.")


if __name__ == "__main__":
    main()
