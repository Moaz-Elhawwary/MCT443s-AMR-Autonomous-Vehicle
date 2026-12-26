import math

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import Int64MultiArray

from amr_control import settings as S
from amr_control.drive_logic import MAX_SPEED_MPS
from amr_control.robot_driver import backlash_target


class SimHardware(Node):
    def __init__(self):
        super().__init__("sim_hardware")
        self.cmd_steer, self.cmd_thr, self.cmd_t = 0.0, 0.0, -1e9
        self.v, self.steer = 0.0, 0.0
        self.dist = 0.0
        self.backlash = float(self.declare_parameter("backlash_deg", 0.0).value)
        self.steer_lag = float(self.declare_parameter("steer_lag_s", 0.0).value)
        self.steer_gain = float(self.declare_parameter("steer_gain", 1.0).value)
        self.steer_offset = math.radians(float(self.declare_parameter("steer_offset_deg", 0.0).value))
        self.cmd_hist = []
        r = S.SERVO_DEG_PER_WHEEL_DEG
        self.bl_ref, self.bl_dir = S.SERVO_CENTER_DEG, 1
        self.horn = S.SERVO_CENTER_DEG
        self.t_prev = None
        self.m_per_tick = math.pi * S.WHEEL_DIAMETER / S.ENCODER_TICKS_PER_REV
        self.accel = MAX_SPEED_MPS * S.HIWONDER_ACCEL / S.HIWONDER_MAX_SPEED
        self.steer_rate = math.radians(S.SERVO_RATE_DEG_S / S.SERVO_DEG_PER_WHEEL_DEG)
        self.create_subscription(AckermannDriveStamped, S.TOPIC_CMD_DRIVE, self.on_cmd, 10)
        self.create_subscription(LaserScan, "/sim/ultrasonic_scan", self.on_scan, qos_profile_sensor_data)
        self.pub_vel = self.create_publisher(Twist, "/model/amr/cmd_vel", 10)
        self.pub_ticks = self.create_publisher(Int64MultiArray, S.TOPIC_WHEEL_TICKS, 20)
        self.pub_range = self.create_publisher(Range, S.TOPIC_ULTRASONIC, 10)
        self.create_timer(1.0 / S.DRIVER_RATE_HZ, self.tick)
        self.get_logger().info(f"sim_hardware: full throttle = {MAX_SPEED_MPS:.2f} m/s, "
                               f"steer limit {S.STEERING_MAX_DEG} deg")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, msg):
        self.cmd_steer, self.cmd_thr, self.cmd_t = msg.drive.steering_angle, msg.drive.speed, self.now()

    def on_scan(self, msg):
        hits = [r for r in msg.ranges if math.isfinite(r) and msg.range_min <= r <= msg.range_max]
        out = Range()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = S.FRAME_ULTRASONIC
        out.radiation_type = Range.ULTRASOUND
        out.field_of_view = math.radians(S.ULTRASONIC_FOV_DEG)
        out.min_range, out.max_range = 0.02, 4.0
        out.range = min(hits) if hits else math.inf
        self.pub_range.publish(out)

    def tick(self):
        now = self.now()
        if self.t_prev is None:
            self.t_prev = now
            return
        dt, self.t_prev = now - self.t_prev, now
        if dt <= 0:
            return
        fresh = now - self.cmd_t <= S.CMD_TIMEOUT
        thr = max(-S.MAX_REVERSE_THROTTLE, min(1.0, self.cmd_thr)) if fresh else 0.0
        lim = math.radians(S.STEERING_MAX_DEG)
        want_steer = max(-lim, min(lim, self.cmd_steer)) if fresh else 0.0
        if self.steer_lag > 0:
            self.cmd_hist.append((now, want_steer))
            while len(self.cmd_hist) > 1 and self.cmd_hist[1][0] <= now - self.steer_lag:
                self.cmd_hist.pop(0)
            want_steer = self.cmd_hist[0][1]
        v_want = thr * MAX_SPEED_MPS
        self.v += max(-self.accel * dt, min(self.accel * dt, v_want - self.v))
        self.steer += max(-self.steer_rate * dt, min(self.steer_rate * dt, want_steer - self.steer))
        wheel = self.steer
        if self.backlash > 0:
            r = S.SERVO_DEG_PER_WHEEL_DEG
            cmd = S.SERVO_CENTER_DEG + r * math.degrees(self.steer)
            if S.SERVO_BACKLASH_DEG > 0:
                cmd, self.bl_ref, self.bl_dir = backlash_target(cmd, self.bl_ref, self.bl_dir)
            self.horn = min(max(self.horn, cmd - self.backlash / 2), cmd + self.backlash / 2)
            wheel = math.radians((self.horn - S.SERVO_CENTER_DEG) / r)

        wheel = wheel * self.steer_gain + self.steer_offset
        tw = Twist()
        tw.linear.x = self.v
        tw.angular.z = self.v * math.tan(wheel) / S.WHEELBASE_M
        self.pub_vel.publish(tw)

        self.dist += self.v * dt
        n = int(round(self.dist / self.m_per_tick))
        self.pub_ticks.publish(Int64MultiArray(data=[n, n]))


def main():
    rclpy.init()
    node = SimHardware()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
