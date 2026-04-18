from djitellopy import Tello
import time
import cv2

try:
    def main():
        tello = Tello()
        tello.connect()
        print(f"Battery: {tello.get_battery()}%")

        tello.takeoff()
        time.sleep(2)

        forward_speed = 30
        duration = 5

        print("Flying straight. Press 'q' for emergency land.")

        start_time = time.time()

        while True:

            tello.send_rc_control(0, forward_speed, 0, 0)

            # emergency key check
            if cv2.waitKey(1) & 0xFF == ord('q'):
                print("Emergency landing!")
                tello.send_rc_control(0,0,0,0)
                tello.land()
                return

            if time.time() - start_time > duration:
                break

            time.sleep(0.05)

        tello.send_rc_control(0, 0, 0, 0)
        time.sleep(1)
        tello.land()
        print("Mission complete.")

    if __name__ == "__main__":
        main()

finally:
    Tello().send_rc_control(0,0,0,0)
    Tello().land()