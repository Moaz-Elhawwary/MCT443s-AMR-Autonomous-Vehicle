import math
import statistics
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range

from amr_control import gpio
from amr_control import settings as S


class UltrasonicNode(Node):
    def __init__(self):
        super().__init__("ultrasonic")
        self.pub = self.create_publisher(Range, S.TOPIC_ULTRASONIC, 10)
        self.history = []
        self.rise_tick = None
        self.echo_s = None
        self.done = threading.Event()
        self.no_pulse = 0

        self.enabled = gpio.pins_set(S.ULTRASONIC_TRIG_PIN, S.ULTRASONIC_ECHO_PIN)
        if not self.enabled:
            self.get_logger().warn(
                "Ultrasonic pins not set (or lgpio missing) -> DRY RUN, publishing nothing.")
            return

        import lgpio
        self.lg = lgpio
        h = gpio.chip()
        lgpio.gpio_claim_output(h, S.ULTRASONIC_TRIG_PIN, 0)
        lgpio.gpio_claim_alert(h, S.ULTRASONIC_ECHO_PIN, lgpio.BOTH_EDGES)
        self.cb = lgpio.callback(h, S.ULTRASONIC_ECHO_PIN, lgpio.BOTH_EDGES, self.on_edge)
        self.create_timer(1.0 / S.ULTRASONIC_RATE_HZ, self.measure)
        self.get_logger().info(
            f"Ultrasonic on TRIG={S.ULTRASONIC_TRIG_PIN} ECHO={S.ULTRASONIC_ECHO_PIN}")

    def on_edge(self, _chip, _gpio, level, tick_ns):
        if level == 1:
            self.rise_tick = tick_ns
        elif level == 0 and self.rise_tick is not None:
            self.echo_s = (tick_ns - self.rise_tick) * 1e-9
            self.done.set()

    def measure(self):
        h = gpio.chip()
        self.rise_tick, self.echo_s = None, None
        self.done.clear()
        self.lg.gpio_write(h, S.ULTRASONIC_TRIG_PIN, 1)
        time.sleep(10e-6)
        self.lg.gpio_write(h, S.ULTRASONIC_TRIG_PIN, 0)

        dist = math.inf
        got = self.done.wait(S.ULTRASONIC_TIMEOUT)
        self.no_pulse = 0 if self.rise_tick is not None else self.no_pulse + 1
        if self.no_pulse >= 3:
            self.get_logger().error("Ultrasonic: no echo pulse at all (wiring / power?) -> not publishing",
                                    throttle_duration_sec=2.0)
            return
        if got and self.echo_s is not None:
            d = self.echo_s * S.SPEED_OF_SOUND / 2.0
            if S.ULTRASONIC_MIN_RANGE <= d <= S.ULTRASONIC_MAX_RANGE:
                dist = d

        self.history.append(dist)
        self.history = self.history[-max(1, S.ULTRASONIC_MEDIAN_SAMPLES):]
        self.publish(statistics.median(self.history))

    def publish(self, dist):
        msg = Range()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = S.FRAME_ULTRASONIC
        msg.radiation_type = Range.ULTRASOUND
        msg.field_of_view = math.radians(S.ULTRASONIC_FOV_DEG)
        msg.min_range = float(S.ULTRASONIC_MIN_RANGE)
        msg.max_range = float(S.ULTRASONIC_MAX_RANGE)
        msg.range = float(dist)
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = UltrasonicNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
