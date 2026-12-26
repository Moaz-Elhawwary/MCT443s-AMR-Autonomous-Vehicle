import glob
import os
import time

from amr_control import gpio
from amr_control import settings as S


def safe_deg(deg):
    return max(S.SERVO_ABS_MIN_DEG, min(S.SERVO_ABS_MAX_DEG, deg))


def deg_to_us(deg):
    deg = safe_deg(deg)
    return S.SERVO_MIN_US + deg / 180.0 * (S.SERVO_MAX_US - S.SERVO_MIN_US)


class HardwareServo:

    def __init__(self, channel=0, freq_hz=50):
        chips = sorted(glob.glob("/sys/class/pwm/pwmchip*"))
        if not chips:
            raise OSError("no /sys/class/pwm/pwmchip* (add dtoverlay=pwm,pin=18,func=2 and reboot)")
        self.base = None
        for chip in chips:
            try:
                with open(f"{chip}/npwm") as f:
                    if int(f.read()) > channel:
                        self.base = chip
                        break
            except OSError:
                continue
        if self.base is None:
            raise OSError("no PWM chip with channel %d" % channel)
        self.pwm = f"{self.base}/pwm{channel}"
        if not os.path.isdir(self.pwm):
            self._write(f"{self.base}/export", channel)
            for _ in range(50):
                if os.path.exists(f"{self.pwm}/period"):
                    break
                time.sleep(0.02)
        self.period_ns = int(1e9 / freq_hz)
        try:
            self._write(f"{self.pwm}/duty_cycle", 0)
        except OSError:
            pass
        self._write(f"{self.pwm}/period", self.period_ns)
        self.last = None
        self.enabled = False

    @staticmethod
    def _write(path, value):
        with open(path, "w") as f:
            f.write(str(int(value)))

    def set_us(self, pulse_us):
        duty = int(pulse_us * 1000)
        if duty == self.last:
            return
        self._write(f"{self.pwm}/duty_cycle", duty)
        self.last = duty
        if not self.enabled:
            self._write(f"{self.pwm}/enable", 1)
            self.enabled = True

    def close(self):
        pass

    def describe(self):
        return f"hardware PWM ({os.path.basename(self.base)}/pwm0)"


class LgpioServo:
    def __init__(self):
        import lgpio
        self.lg = lgpio
        self.h = gpio.chip()
        lgpio.gpio_claim_output(self.h, S.SERVO_PIN, 0)
        self.last = None

    def set_us(self, pulse_us):
        us = int(pulse_us)
        if us == self.last:
            return
        self.lg.tx_servo(self.h, S.SERVO_PIN, us, S.SERVO_FREQ_HZ)
        self.last = us

    def close(self):
        self.lg.tx_servo(self.h, S.SERVO_PIN, 0)

    def describe(self):
        return f"lgpio software PWM (GPIO{S.SERVO_PIN})"


def make_servo(log=print):
    if S.SERVO_PIN is None:
        return None
    if S.SERVO_BACKEND == "hw_pwm":
        try:
            return HardwareServo(channel=0, freq_hz=S.SERVO_FREQ_HZ)
        except OSError as exc:
            log(f"hardware PWM not available ({exc}); falling back to lgpio")
    if gpio.available():
        return LgpioServo()
    return None
