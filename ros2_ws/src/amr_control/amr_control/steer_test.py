import math
import sys
import threading
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node

from amr_control import settings as S

USAGE = ('wheel angle in degrees (+ = left), Enter: "5" | "-5 0.2" (with throttle) | '
         '"s" sweep 0 > +10 > 0 > -10 > 0 | "q" quit')
MAX_TEST_THROTTLE = 0.3


class SteerTest(Node):
    def __init__(self):
        super().__init__("steer_test")
        self.pub = self.create_publisher(AckermannDriveStamped, "/cmd_drive", 10)
        self.deg, self.thr = 0.0, 0.0
        self.create_timer(0.05, self.send)

    def send(self):
        m = AckermannDriveStamped()
        m.drive.steering_angle = math.radians(self.deg)
        m.drive.speed = float(self.thr)
        self.pub.publish(m)

    def set(self, deg, thr=0.0):
        self.deg = max(-S.STEERING_MAX_DEG, min(S.STEERING_MAX_DEG, float(deg)))
        self.thr = max(0.0, min(MAX_TEST_THROTTLE, float(thr)))
        servo = S.SERVO_CENTER_DEG + S.SERVO_DEG_PER_WHEEL_DEG * self.deg
        print(f"wheels {self.deg:+.1f} deg -> servo about {servo:.1f} deg "
              f"(+/-{S.SERVO_BACKLASH_DEG / 2:.1f} backlash comp.), throttle {self.thr:.2f}", flush=True)


def main():
    rclpy.init()
    node = SteerTest()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    time.sleep(0.5)
    if node.count_subscribers("/cmd_drive") == 0:
        print("no robot_driver listening on /cmd_drive: press Start sensors (panel) first")
    try:
        if len(sys.argv) > 1:
            node.set(float(sys.argv[1]))
            time.sleep(3.0)
        else:
            print(USAGE)
            while True:
                line = input("> ").strip().lower()
                if line in ("q", "quit", "exit"):
                    break
                if line == "s":
                    for d in (0, 10, 0, -10, 0):
                        node.set(d)
                        time.sleep(2.0)
                    continue
                try:
                    parts = [float(p) for p in line.split()]
                    node.set(parts[0], parts[1] if len(parts) > 1 else 0.0)
                except (ValueError, IndexError):
                    print("type: angle [throttle], s, or q")
    except (KeyboardInterrupt, EOFError):
        pass
    node.set(0.0, 0.0)
    time.sleep(0.5)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
