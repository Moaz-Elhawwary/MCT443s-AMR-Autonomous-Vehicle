import collections

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class CameraDelay(Node):
    def __init__(self):
        super().__init__("camera_delay")
        self.delay = float(self.declare_parameter("delay_s", 0.1).value)
        self.buf = collections.deque()
        self.pub = self.create_publisher(Image, "/camera/image_raw", qos_profile_sensor_data)
        self.create_subscription(Image, "/sim/camera_raw", self.on_img, qos_profile_sensor_data)
        self.create_timer(0.005, self.flush)
        self.get_logger().info(f"camera delayed by {self.delay * 1000:.0f} ms")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_img(self, msg):
        self.buf.append((self.now(), msg))

    def flush(self):
        t = self.now()
        while self.buf and t - self.buf[0][0] >= self.delay:
            self.pub.publish(self.buf.popleft()[1])


def main():
    rclpy.init()
    rclpy.spin(CameraDelay())


if __name__ == "__main__":
    main()
