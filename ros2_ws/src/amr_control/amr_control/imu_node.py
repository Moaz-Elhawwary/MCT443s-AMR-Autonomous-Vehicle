import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

from amr_control import i2c_bus
from amr_control import settings as S
from amr_control.calibrate_imu import apply_axis_map, load_calibration

G_TO_MS2 = 9.80665


class ImuNode(Node):
    def __init__(self):
        super().__init__("imu")
        self.pub = self.create_publisher(Imu, S.TOPIC_IMU, 20)
        self.dev = None
        self.gyro_lsb = 131.0
        self.accel_lsb = 16384.0
        self.gyro_bias_dps = [0.0, 0.0, 0.0]
        self.axis_map = dict(S.IMU_AXIS_MAP)
        self.error_count = 0

        if S.IMU_I2C_ADDRESS is None or not i2c_bus.available():
            self.get_logger().warn(
                "IMU_I2C_ADDRESS not set or smbus2/smbus missing -> IMU disabled (dry run).")
            return

        cal = load_calibration()
        if cal and "axis_map" in cal:
            self.axis_map = {k: tuple(v) for k, v in cal["axis_map"].items()}
            self.get_logger().info(f"Loaded IMU axis_map from {S.IMU_CAL_FILE}: {self.axis_map}")
        else:
            self.get_logger().info(
                f"Using settings.IMU_AXIS_MAP={self.axis_map} "
                f"(run `ros2 run amr_control calibrate_imu` after mounting).")

        try:
            self.dev = i2c_bus.I2CDevice(S.IMU_I2C_BUS, S.IMU_I2C_ADDRESS)
            self.gyro_lsb, self.accel_lsb, who = i2c_bus.mpu6050_init(
                self.dev,
                gyro_range_dps=S.IMU_GYRO_RANGE_DPS,
                accel_range_g=S.IMU_ACCEL_RANGE_G,
                dlpf_cfg=S.IMU_DLPF_CFG,
                sample_rate_hz=S.IMU_RATE_HZ,
            )
            self.get_logger().info(
                f"MPU6050 ready on bus {S.IMU_I2C_BUS} addr 0x{S.IMU_I2C_ADDRESS:02X} "
                f"(WHO_AM_I=0x{who:02X}, gyro=+/-{S.IMU_GYRO_RANGE_DPS} deg/s, DLPF={S.IMU_DLPF_CFG})")
        except Exception as exc:
            self.get_logger().error(f"Failed to initialize MPU6050: {exc} -> IMU disabled.")
            self.dev = None
            return

        self._calibrate_startup_bias()
        self.create_timer(1.0 / S.IMU_RATE_HZ, self.tick)

    def _calibrate_startup_bias(self):
        dur = max(0.0, float(S.IMU_STARTUP_CAL_TIME))
        if dur <= 0.0:
            return
        self.get_logger().info(f"Calibrating IMU gyro bias for {dur:.1f} s (keep robot still)...")
        sums = [0.0, 0.0, 0.0]
        count = 0
        t0 = time.monotonic()
        while time.monotonic() - t0 < dur:
            try:
                _, gyro, _ = i2c_bus.mpu6050_read_raw(self.dev)
                for i in range(3):
                    sums[i] += gyro[i] / self.gyro_lsb
                count += 1
            except OSError:
                pass
            time.sleep(0.005)
        if count > 0:
            self.gyro_bias_dps = [s / count for s in sums]
            self.get_logger().info(
                f"IMU bias ready ({count} samples): "
                f"gx={self.gyro_bias_dps[0]:+.3f}, gy={self.gyro_bias_dps[1]:+.3f}, "
                f"gz={self.gyro_bias_dps[2]:+.3f} deg/s")

    def tick(self):
        if self.dev is None:
            return
        try:
            acc_raw, gyro_raw, _ = i2c_bus.mpu6050_read_raw(self.dev)
            self.error_count = 0
        except OSError as exc:
            self.error_count += 1
            if self.error_count == 1 or self.error_count % 50 == 0:
                self.get_logger().warn(f"IMU I2C read error (#{self.error_count}): {exc}")
            if self.error_count >= 10:
                try:
                    self.dev.reopen()
                    i2c_bus.mpu6050_init(
                        self.dev, S.IMU_GYRO_RANGE_DPS, S.IMU_ACCEL_RANGE_G,
                        S.IMU_DLPF_CFG, S.IMU_RATE_HZ)
                    self.error_count = 0
                except Exception:
                    pass
            return

        acc_chip = (
            (acc_raw[0] / self.accel_lsb) * G_TO_MS2,
            (acc_raw[1] / self.accel_lsb) * G_TO_MS2,
            (acc_raw[2] / self.accel_lsb) * G_TO_MS2,
        )
        gyro_chip = (
            math.radians(gyro_raw[0] / self.gyro_lsb - self.gyro_bias_dps[0]),
            math.radians(gyro_raw[1] / self.gyro_lsb - self.gyro_bias_dps[1]),
            math.radians(gyro_raw[2] / self.gyro_lsb - self.gyro_bias_dps[2]),
        )

        ax, ay, az = apply_axis_map(acc_chip, self.axis_map)
        gx, gy, gz = apply_axis_map(gyro_chip, self.axis_map)

        if abs(gz) < S.IMU_GYRO_Z_DEADBAND:
            gz = 0.0

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = S.IMU_FRAME
        msg.orientation_covariance[0] = -1.0

        msg.angular_velocity.x = gx
        msg.angular_velocity.y = gy
        msg.angular_velocity.z = gz
        msg.angular_velocity_covariance[0] = S.IMU_GYRO_Z_VARIANCE
        msg.angular_velocity_covariance[4] = S.IMU_GYRO_Z_VARIANCE
        msg.angular_velocity_covariance[8] = S.IMU_GYRO_Z_VARIANCE

        msg.linear_acceleration.x = ax
        msg.linear_acceleration.y = ay
        msg.linear_acceleration.z = az
        msg.linear_acceleration_covariance[0] = S.IMU_ACCEL_VARIANCE
        msg.linear_acceleration_covariance[4] = S.IMU_ACCEL_VARIANCE
        msg.linear_acceleration_covariance[8] = S.IMU_ACCEL_VARIANCE

        self.pub.publish(msg)

    def destroy_node(self):
        if self.dev is not None:
            self.dev.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = ImuNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
