from djitellopy import Tello
from pynput import keyboard
import time
import random

# Global emergency flag
emergency_stop = False


# ---------- SAFETY KEY ----------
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


# ---------- MAIN ----------
def main():
    global emergency_stop

    tello = Tello()
    tello.connect()
    print(f"Battery: {tello.get_battery()}%")

    start_keyboard_listener()

    tello.takeoff()
    time.sleep(2)

    print("Starting Random Walk (Press 'q' to land immediately)")

    duration = 30              # total flight time
    update_interval = 1.2      # seconds between new random velocities
    max_speed = 40             # clamp speed
    vertical_enabled = True    # set False for 2D only

    start_time = time.time()
    last_update = 0

    # Initial velocities
    left_right = 0
    forward_back = 0
    up_down = 0

    try:
        while True:

            if emergency_stop:
                break

            t = time.time() - start_time
            if t > duration:
                break

            # Update random velocity every interval
            if t - last_update > update_interval:
                left_right = random.randint(-max_speed, max_speed)
                forward_back = random.randint(-max_speed, max_speed)

                if vertical_enabled:
                    up_down = random.randint(-20, 20)
                else:
                    up_down = 0

                last_update = t

            tello.send_rc_control(left_right, forward_back, up_down, 0)
            time.sleep(0.05)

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
