import math
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node
from std_msgs.msg import Empty

from amr_control import i2c_bus
from amr_control.servo_pwm import deg_to_us, make_servo
from amr_control import settings as S

BOARD_REFRESH_S = 0.2


def steer_to_pulse(angle_rad: float) -> float:
    return servo_deg_to_pulse(steer_to_servo_deg(angle_rad))


def steer_to_servo_deg(angle_rad: float) -> float:
    deg = max(-S.STEERING_MAX_DEG, min(S.STEERING_MAX_DEG, math.degrees(angle_rad)))
    direction = 1.0 if S.SERVO_LEFT_DEG >= S.SERVO_RIGHT_DEG else -1.0
    servo = S.SERVO_CENTER_DEG + direction * S.SERVO_DEG_PER_WHEEL_DEG * deg
    lo, hi = sorted((S.SERVO_LEFT_DEG, S.SERVO_RIGHT_DEG))
    return max(lo, min(hi, servo))


BACKLASH_HYST_DEG = 0.3


def backlash_target(target: float, ref: float, direction: int):
    if direction >= 0:
        if target < ref - BACKLASH_HYST_DEG:
            direction, ref = -1, target
        else:
            ref = max(ref, target)
    else:
        if target > ref + BACKLASH_HYST_DEG:
            direction, ref = 1, target
        else:
            ref = min(ref, target)
    return target + direction * S.SERVO_BACKLASH_DEG / 2.0, ref, direction


def servo_deg_to_pulse(deg: float) -> float:
    return deg_to_us(deg)


def throttle_to_speed(throttle: float) -> float:
    return max(-S.MAX_REVERSE_THROTTLE, min(1.0, throttle)) * S.HIWONDER_MAX_SPEED


def hiwonder_duties(d: float):
    out = [0.0, 0.0, 0.0, 0.0]
    out[S.HIWONDER_LEFT_CHANNEL] = S.HIWONDER_LEFT_MOTOR_SIGN * d
    out[S.HIWONDER_RIGHT_CHANNEL] = S.HIWONDER_RIGHT_MOTOR_SIGN * d
    return out


class RobotDriver(Node):
    def __init__(self):
        super().__init__("robot_driver")
        self.steer = 0.0
        self.throttle = 0.0
        self.cmd_t = 0.0
        self.estop_until = 0.0
        self.last_log = 0.0
        self.board = None
        self.i2c_errors = 0
        self.last_duties = None
        self.last_write_t = 0.0
        self.speed_cmd = 0.0
        self.ramp_t = time.monotonic()
        self.bl_ref, self.bl_dir = S.SERVO_CENTER_DEG, 1
        self.servo_deg = S.SERVO_CENTER_DEG + S.SERVO_BACKLASH_DEG / 2.0
        self.servo_t = time.monotonic()

        self.servo = make_servo(lambda m: self.get_logger().warn(m))
        self.servo_on = self.servo is not None
        self._init_hiwonder()

        if self.board is not None:
            motor = (f"Hiwonder 0x{S.HIWONDER_I2C_ADDRESS:02X} "
                     f"L=ch{S.HIWONDER_LEFT_CHANNEL}*{S.HIWONDER_LEFT_MOTOR_SIGN:+d} "
                     f"R=ch{S.HIWONDER_RIGHT_CHANNEL}*{S.HIWONDER_RIGHT_MOTOR_SIGN:+d}")
        else:
            motor = "DRY RUN"
        self.get_logger().info(
            f"robot_driver: servo {self.servo.describe() if self.servo_on else 'DRY RUN'}, "
            f"motor {motor}")

        self.create_subscription(AckermannDriveStamped, S.TOPIC_CMD_DRIVE, self.on_cmd, 10)
        self.create_subscription(Empty, S.TOPIC_ESTOP, self.on_estop, 10)
        self.create_timer(1.0 / S.DRIVER_RATE_HZ, self.tick)

    @property
    def motor_on(self):
        return self.board is not None

    def _init_hiwonder(self):
        if S.HIWONDER_I2C_ADDRESS is None or not i2c_bus.available():
            self.get_logger().warn("HIWONDER_I2C_ADDRESS not set or smbus2/smbus missing -> motors DRY RUN")
            return
        try:
            self.board = i2c_bus.I2CDevice(S.HIWONDER_I2C_BUS, S.HIWONDER_I2C_ADDRESS)
            i2c_bus.hiwonder_init(self.board, motor_type=S.HIWONDER_MOTOR_TYPE,
                                  encoder_polarity=S.HIWONDER_ENCODER_POLARITY)
            i2c_bus.hiwonder_set_pwm(self.board, [0, 0, 0, 0])
        except Exception as exc:
            self.get_logger().error(f"Hiwonder board not reachable: {exc} -> motors DRY RUN")
            self.board = None

    def _board_stop(self):
        for fn in (i2c_bus.hiwonder_set_speed, i2c_bus.hiwonder_set_pwm):
            try:
                fn(self.board, [0, 0, 0, 0])
            except OSError:
                pass

    def on_estop(self, _msg):
        self.estop_until = time.monotonic() + S.ESTOP_HOLD_S
        self.steer, self.throttle, self.speed_cmd = 0.0, 0.0, 0.0
        if self.board is not None:
            self._board_stop()
            self.last_duties = [0, 0, 0, 0]
        self.get_logger().warn("E-STOP: motors zeroed")

    def on_cmd(self, msg):
        if time.monotonic() < self.estop_until:
            return
        self.steer = msg.drive.steering_angle
        self.throttle = msg.drive.speed
        self.cmd_t = time.monotonic()

    def tick(self):
        now = time.monotonic()
        if now - self.cmd_t > S.CMD_TIMEOUT or now < self.estop_until:
            self.steer, self.throttle = 0.0, 0.0
            self.speed_cmd = 0.0
        self.apply(servo_deg_to_pulse(self.servo_step(now)))

    def servo_step(self, now):
        dt = min(0.1, max(0.0, now - self.servo_t))
        self.servo_t = now
        target = steer_to_servo_deg(self.steer)
        if S.SERVO_BACKLASH_DEG > 0:
            target, self.bl_ref, self.bl_dir = backlash_target(target, self.bl_ref, self.bl_dir)
        step = S.SERVO_RATE_DEG_S * dt
        self.servo_deg += max(-step, min(step, target - self.servo_deg))
        return self.servo_deg

    def ramp_speed(self, now):
        dt = min(0.1, max(0.0, now - self.ramp_t))
        self.ramp_t = now
        target = throttle_to_speed(self.throttle)
        speeding_up = abs(target) > abs(self.speed_cmd) and target * self.speed_cmd >= 0
        rate = S.HIWONDER_ACCEL if speeding_up else S.HIWONDER_DECEL
        step = rate * dt
        self.speed_cmd += max(-step, min(step, target - self.speed_cmd))
        return self.speed_cmd

    def _write_board(self):
        now = time.monotonic()
        try:
            duties = [int(round(v)) for v in hiwonder_duties(self.ramp_speed(now))]
            if duties == self.last_duties and now - self.last_write_t < BOARD_REFRESH_S:
                return
            i2c_bus.hiwonder_set_speed(self.board, duties)
            self.last_duties, self.last_write_t = duties, now
            self.i2c_errors = 0
        except OSError as exc:
            self.i2c_errors += 1
            self.get_logger().error(f"Hiwonder write failed ({self.i2c_errors}x): {exc}",
                                    throttle_duration_sec=1.0)
            if self.i2c_errors % 10 == 0:
                self.board.reopen()

    def apply(self, pulse_us):
        if self.servo_on:
            self.servo.set_us(pulse_us)
        if self.board is not None:
            self._write_board()

        now = time.monotonic()
        if (not self.servo_on or not self.motor_on) and now - self.last_log > S.DRY_RUN_LOG_PERIOD:
            self.get_logger().info(
                f"[dry run] steer {math.degrees(self.steer):+5.1f} deg -> servo {pulse_us:4.0f} us | "
                f"throttle {self.throttle:.2f} -> board speed {throttle_to_speed(self.throttle):.1f}")
            self.last_log = now

    def stop(self):
        self.steer, self.throttle = 0.0, 0.0
        try:
            self.apply(servo_deg_to_pulse(S.SERVO_CENTER_DEG))
        except Exception:
            pass
        if self.board is not None:
            self._board_stop()


def main():
    rclpy.init()
    node = RobotDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
