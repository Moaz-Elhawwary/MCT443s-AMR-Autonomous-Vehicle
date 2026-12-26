import sys
import time

from amr_control import settings as S
from amr_control.servo_pwm import deg_to_us, make_servo, safe_deg


def pulse(deg):
    return int(deg_to_us(deg))


def main():
    servo = make_servo()
    if servo is None:
        print("no servo output (SERVO_PIN not set, no hardware PWM and no lgpio)")
        return 1
    print("servo output:", servo.describe())

    def go(deg):
        us = pulse(deg)
        servo.set_us(us)
        note = "" if safe_deg(deg) == deg else f"  (clamped from {deg:.1f}: mechanical stop)"
        print(f"servo -> {safe_deg(deg):.1f} deg ({us} us){note}", flush=True)

    try:
        if len(sys.argv) > 1:
            go(float(sys.argv[1]))
            time.sleep(2.0)
            return 0
        print(f"Centre is {S.SERVO_CENTER_DEG} deg, limits now LEFT {S.SERVO_LEFT_DEG} / RIGHT "
              f"{S.SERVO_RIGHT_DEG}. Stops: {S.SERVO_ABS_MIN_DEG}..{S.SERVO_ABS_MAX_DEG} deg. "
              "Type an angle (q = quit).")
        go(S.SERVO_CENTER_DEG)
        while True:
            line = input("angle> ").strip().lower()
            if line in ("q", "quit", "exit"):
                break
            try:
                go(float(line))
            except ValueError:
                print("type a number 0..180, or q")
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        if len(sys.argv) <= 1:
            go(S.SERVO_CENTER_DEG)
            time.sleep(0.5)
        servo.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
