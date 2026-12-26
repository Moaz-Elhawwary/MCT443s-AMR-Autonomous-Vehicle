import math
import os
import select
import struct
import threading
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node
from std_msgs.msg import Empty, String

from amr_control import settings as S

JS_EVENT_BUTTON = 0x01
JS_EVENT_AXIS = 0x02
JS_EVENT_INIT = 0x80
JS_FMT = "IhBB"
JS_SIZE = struct.calcsize(JS_FMT)


def trigger01(v: float) -> float:
    return max(0.0, min(1.0, (v + 32767.0) / 65534.0))


def stick(v: float) -> float:
    x = max(-1.0, min(1.0, v / 32767.0))
    if abs(x) < S.TELEOP_DEADZONE:
        return 0.0
    return math.copysign((abs(x) - S.TELEOP_DEADZONE) / (1.0 - S.TELEOP_DEADZONE), x)


def command(axes: dict):
    steer = -stick(axes.get(S.TELEOP_AXIS_STEER, 0.0)) * math.radians(S.STEERING_MAX_DEG)
    fwd = trigger01(axes.get(S.TELEOP_AXIS_FORWARD, -32767.0))
    rev = trigger01(axes.get(S.TELEOP_AXIS_REVERSE, -32767.0))
    fwd = 0.0 if fwd < S.TELEOP_DEADZONE else fwd
    rev = 0.0 if rev < S.TELEOP_DEADZONE else rev
    throttle = fwd * S.TELEOP_MAX_SPEED - rev * S.TELEOP_MAX_REVERSE
    return steer, throttle


class Teleop(Node):
    def __init__(self):
        super().__init__("teleop")
        self.pub = self.create_publisher(AckermannDriveStamped, S.TOPIC_CMD_DRIVE, 10)
        self.pub_estop = self.create_publisher(Empty, S.TOPIC_ESTOP, 10)
        self.pub_status = self.create_publisher(String, "/teleop/status", 10)
        self.lock = threading.Lock()
        self.axes = {}
        self.connected = False
        self.estop_pressed = False
        threading.Thread(target=self.reader, daemon=True).start()
        self.create_timer(1.0 / S.TELEOP_RATE_HZ, self.tick)
        self.create_timer(0.5, self.status)
        self.get_logger().info(
            f"teleop on {S.TELEOP_DEVICE}: left stick steers, R2 forward (max {S.TELEOP_MAX_SPEED}), "
            f"L2 reverse (max {S.TELEOP_MAX_REVERSE}), Circle = E-STOP")

    def reader(self):
        while rclpy.ok():
            try:
                fd = os.open(S.TELEOP_DEVICE, os.O_RDONLY | os.O_NONBLOCK)
            except OSError:
                with self.lock:
                    self.connected = False
                    self.axes = {}
                time.sleep(1.0)
                continue
            with self.lock:
                self.connected = True
                self.axes = {}
            self.get_logger().info("controller connected")
            try:
                while rclpy.ok():
                    r, _, _ = select.select([fd], [], [], 0.5)
                    if not r:
                        continue
                    data = os.read(fd, JS_SIZE * 16)
                    if not data:
                        raise OSError("controller closed")
                    for i in range(0, len(data) - JS_SIZE + 1, JS_SIZE):
                        _, value, etype, number = struct.unpack(JS_FMT, data[i:i + JS_SIZE])
                        kind = etype & ~JS_EVENT_INIT
                        with self.lock:
                            if kind == JS_EVENT_AXIS:
                                self.axes[number] = float(value)
                            elif kind == JS_EVENT_BUTTON and number == S.TELEOP_BUTTON_ESTOP and value and not etype & JS_EVENT_INIT:
                                self.estop_pressed = True
            except OSError as exc:
                self.get_logger().warn(f"controller lost: {exc}")
            finally:
                os.close(fd)
                with self.lock:
                    self.connected = False
                    self.axes = {}

    def tick(self):
        with self.lock:
            connected, axes, estop = self.connected, dict(self.axes), self.estop_pressed
            self.estop_pressed = False
        if estop:
            for _ in range(3):
                self.pub_estop.publish(Empty())
            self.get_logger().warn("E-STOP from the controller")
        if not connected:
            return
        steer, throttle = command(axes)
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.drive.steering_angle = float(steer)
        msg.drive.speed = float(throttle)
        self.pub.publish(msg)

    def status(self):
        with self.lock:
            self.pub_status.publish(String(data="connected" if self.connected else "no controller"))


def main():
    rclpy.init()
    node = Teleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
