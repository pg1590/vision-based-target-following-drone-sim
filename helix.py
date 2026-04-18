from djitellopy import Tello
from pynput import keyboard
import time
import math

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

    print("Starting Helix trajectory (Press 'q' to land immediately)")

    # Helix parameters
    radius = 40        # horizontal size
    omega = 0.8        # angular speed
    vertical_speed = 20  # constant up velocity
    duration = 25      # seconds
    max_altitude_speed = 30  # clamp vertical

    start_time = time.time()

    try:
        while True:

            if emergency_stop:
                break

            t = time.time() - start_time
            if t > duration:
                break

            # Horizontal circular velocity components
            vx = radius * omega * math.cos(omega * t)
            vy = radius * omega * math.sin(omega * t)

            left_right = int(vx)
            forward_back = int(vy)
            up_down = int(vertical_speed)

            # Clamp RC values
            left_right = max(min(left_right, 50), -50)
            forward_back = max(min(forward_back, 50), -50)
            up_down = max(min(up_down, max_altitude_speed), -max_altitude_speed)

            tello.send_rc_control(left_right, forward_back, up_down, 0)

            time.sleep(0.05)  # 20 Hz control loop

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
