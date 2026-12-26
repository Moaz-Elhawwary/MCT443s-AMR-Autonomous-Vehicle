import rclpy
from rclpy.node import Node
from std_msgs.msg import Int64MultiArray

from amr_control import i2c_bus
from amr_control import settings as S


class EncoderNode(Node):
    def __init__(self):
        super().__init__("encoders")
        self.pub = self.create_publisher(Int64MultiArray, S.TOPIC_WHEEL_TICKS, 20)
        self.dev = None
        self.error_count = 0

        self._init_hiwonder()

    def _init_hiwonder(self):
        if S.HIWONDER_I2C_ADDRESS is None or not i2c_bus.available():
            self.get_logger().warn(
                "HIWONDER_I2C_ADDRESS not set or smbus2/smbus missing -> encoders disabled (dry run).")
            return
        try:
            self.dev = i2c_bus.I2CDevice(S.HIWONDER_I2C_BUS, S.HIWONDER_I2C_ADDRESS)
            i2c_bus.hiwonder_init(
                self.dev,
                motor_type=S.HIWONDER_MOTOR_TYPE,
                encoder_polarity=S.HIWONDER_ENCODER_POLARITY,
            )
            totals = i2c_bus.hiwonder_read_encoders(self.dev)
            self.get_logger().info(
                f"Hiwonder encoders ready on bus {S.HIWONDER_I2C_BUS} addr 0x{S.HIWONDER_I2C_ADDRESS:02X} "
                f"(L=ch{S.HIWONDER_LEFT_CHANNEL}*{S.HIWONDER_LEFT_SIGN:+d}, "
                f"R=ch{S.HIWONDER_RIGHT_CHANNEL}*{S.HIWONDER_RIGHT_SIGN:+d}, init={totals})")
        except Exception as exc:
            self.get_logger().error(f"Failed to initialize Hiwonder board: {exc} -> encoders disabled.")
            self.dev = None
            return
        self.create_timer(1.0 / S.ENCODER_RATE_HZ, self.tick_hiwonder)

    def tick_hiwonder(self):
        if self.dev is None:
            return
        try:
            totals = i2c_bus.hiwonder_read_encoders(self.dev)
            self.error_count = 0
        except OSError as exc:
            self.error_count += 1
            if self.error_count == 1 or self.error_count % 25 == 0:
                self.get_logger().warn(f"Hiwonder I2C read error (#{self.error_count}): {exc}")
            if self.error_count >= 5:
                try:
                    self.dev.reopen()
                    i2c_bus.hiwonder_init(
                        self.dev,
                        motor_type=S.HIWONDER_MOTOR_TYPE,
                        encoder_polarity=S.HIWONDER_ENCODER_POLARITY,
                    )
                    self.error_count = 0
                except Exception:
                    pass
            return

        left = int(S.HIWONDER_LEFT_SIGN * totals[S.HIWONDER_LEFT_CHANNEL])
        right = int(S.HIWONDER_RIGHT_SIGN * totals[S.HIWONDER_RIGHT_CHANNEL])
        self.pub.publish(Int64MultiArray(data=[left, right]))

    def destroy_node(self):
        if self.dev is not None:
            self.dev.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = EncoderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
