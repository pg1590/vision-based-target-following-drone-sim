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

    print("Starting Spiral trajectory (Press 'q' to land immediately)")

    # Spiral parameters
    omega = 0.8        # angular speed
    radial_rate = 2.0  # how fast radius grows
    max_radius = 60    # limit to prevent runaway drift
    duration = 25      # seconds

    start_time = time.time()

    try:
        while True:

            if emergency_stop:
                break

            t = time.time() - start_time
            if t > duration:
                break

            # Radius grows linearly with time
            r = radial_rate * t
            r = min(r, max_radius)

            # Velocity components from spiral parametric form
            vx = r * omega * math.cos(omega * t) + radial_rate * math.sin(omega * t)
            vy = r * omega * math.sin(omega * t) - radial_rate * math.cos(omega * t)

            left_right = int(vx)
            forward_back = int(vy)

            # Clamp RC values
            left_right = max(min(left_right, 50), -50)
            forward_back = max(min(forward_back, 50), -50)

            tello.send_rc_control(left_right, forward_back, 0, 0)

            time.sleep(0.05)  # 20 Hz loop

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
