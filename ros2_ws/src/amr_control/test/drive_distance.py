import math
import sys
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Int64MultiArray

DIST = float(sys.argv[1]) if len(sys.argv) > 1 else 1.0
THROTTLE = float(sys.argv[2]) if len(sys.argv) > 2 else 0.15
TIMEOUT_S = 20.0

rclpy.init()
n = rclpy.create_node("drive_distance")
pub = n.create_publisher(AckermannDriveStamped, "/cmd_drive", 10)
st = {"odom": None, "ticks": None}
n.create_subscription(Odometry, "/odom", lambda m: st.__setitem__("odom", m), 10)
n.create_subscription(Int64MultiArray, "/wheel/ticks", lambda m: st.__setitem__("ticks", list(m.data)), 10)


def pose():
    p = st["odom"].pose.pose
    yaw = 2 * math.atan2(p.orientation.z, p.orientation.w)
    return p.position.x, p.position.y, yaw


def send(speed, secs):
    end = time.monotonic() + secs
    while time.monotonic() < end:
        m = AckermannDriveStamped()
        m.drive.speed = float(speed)
        m.drive.steering_angle = 0.0
        pub.publish(m)
        t = time.monotonic()
        while time.monotonic() - t < 0.05:
            rclpy.spin_once(n, timeout_sec=0.01)


t0 = time.monotonic()
while (st["odom"] is None or st["ticks"] is None) and time.monotonic() - t0 < 10:
    rclpy.spin_once(n, timeout_sec=0.1)
if st["odom"] is None or st["ticks"] is None:
    print("no /odom or /wheel/ticks - are encoders, imu and odometry running?")
    sys.exit(1)

send(0.0, 1.0)
x0, y0, h0 = pose()
k0 = st["ticks"]
print(f"start: odom x={x0:.3f} y={y0:.3f} heading={math.degrees(h0):+.1f} deg; driving {DIST} m "
      f"at throttle {THROTTLE}", flush=True)
t0 = time.monotonic()
reason = "timeout"
while time.monotonic() - t0 < TIMEOUT_S:
    send(THROTTLE, 0.05)
    x, y, _ = pose()
    if math.hypot(x - x0, y - y0) >= DIST:
        reason = "reached"
        break
drive_s = time.monotonic() - t0
send(0.0, 1.5)
x, y, h = pose()
k = st["ticks"]
d = math.hypot(x - x0, y - y0)
print(f"stopped ({reason}) after {drive_s:.1f} s", flush=True)
print(f"odom thinks: travelled {d:.3f} m  (dx {x - x0:+.3f}, dy {y - y0:+.3f}), "
      f"heading change {math.degrees(h - h0):+.1f} deg", flush=True)
print(f"wheel ticks: left {k[0] - k0[0]}, right {k[1] - k0[1]}  "
      f"(= {(k[0] - k0[0]) / 1494:.3f} / {(k[1] - k0[1]) / 1494:.3f} wheel turns)", flush=True)
print("now measure the real distance on the floor")
n.destroy_node()
rclpy.shutdown()
