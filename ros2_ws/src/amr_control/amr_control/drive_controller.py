import math

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, Empty, Float32, Header, Int32, String

from amr_control import settings as S
from amr_control.drive_logic import DriveLogic


class DriveController(Node):
    def __init__(self):
        super().__init__("drive_controller")
        self.offset = 0.0
        self.valid = False
        self.valid_t = -1e9
        self.range = math.inf
        self.range_t = -1e9
        self.lane_index = None
        self.heading = 0.0
        self.speed = None
        self.speed_t = -1e9
        self.travelled = 0.0
        self.last_xy = None
        self.pose = None
        self.cam_stamp = None

        self.range_n = 0
        self.yaw_rate = 0.0
        self.create_subscription(Float32, S.TOPIC_LANE_OFFSET, self.on_offset, 10)
        self.create_subscription(Bool, S.TOPIC_LANE_VALID, self.on_valid, 10)
        self.create_subscription(Int32, S.TOPIC_LANE_INDEX, self.on_index, 10)
        self.create_subscription(Float32, S.TOPIC_LANE_HEADING, self.on_heading, 10)
        self.create_subscription(Header, S.TOPIC_LANE_STAMP, self.on_stamp, 10)
        self.create_subscription(Odometry, S.TOPIC_ODOM, self.on_odom, 10)
        self.create_subscription(Range, S.TOPIC_ULTRASONIC, self.on_range, qos_profile_sensor_data)
        self.create_subscription(Empty, S.TOPIC_GO, self.on_go, 10)
        self.go_pending = False
        self.pub = self.create_publisher(AckermannDriveStamped, S.TOPIC_CMD_DRIVE, 10)
        self.pub_state = self.create_publisher(String, S.TOPIC_STATE, 10)
        self.pub_lane = self.create_publisher(Int32, "/mission/lane", 10)
        self.pub_trim = self.create_publisher(Float32, "/mission/trim", 10)
        self.pub_cam_age = self.create_publisher(Float32, "/mission/cam_age", 10)

        self.logic = None
        self.t_prev = None
        self.last_state = None
        self.create_timer(1.0 / S.CONTROL_RATE_HZ, self.tick)
        self.get_logger().info(
            f"drive_controller: stanley K={S.STANLEY_K} steer_source={S.STEER_SOURCE} full={S.FULL_SPEED} change={S.LANE_CHANGE_SPEED} "
            f"switch@{S.SWITCH_RANGE} m "
            f"lane_changes={S.LANE_CHANGES_ENABLED} stop@{S.STOP_DISTANCE_M} m"
            + (" | WAITING for go: ros2 topic pub --once /mission/go std_msgs/msg/Empty" if S.WAIT_FOR_GO else ""))

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_offset(self, msg):
        self.offset = msg.data

    def on_valid(self, msg):
        self.valid = msg.data
        self.valid_t = self._now()

    def on_stamp(self, msg):
        self.cam_stamp = msg.stamp.sec + msg.stamp.nanosec * 1e-9

    def on_heading(self, msg):
        self.heading = msg.data

    def on_odom(self, msg):
        now = self._now()
        v = msg.twist.twist.linear.x
        self.yaw_rate = msg.twist.twist.angular.z
        if self.speed is None or now - self.speed_t > 0.5:
            self.speed = v
        else:
            a = min(1.0, (now - self.speed_t) / max(1e-3, S.SPEED_FILTER_S))
            self.speed += a * (v - self.speed)
        self.speed_t = now
        p = msg.pose.pose.position
        if self.last_xy is not None:
            self.travelled += math.hypot(p.x - self.last_xy[0], p.y - self.last_xy[1])
        self.last_xy = (p.x, p.y)
        q = msg.pose.pose.orientation
        self.pose = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def on_go(self, _msg):
        self.go_pending = True
        self.get_logger().info("go received")

    def on_index(self, msg):
        self.lane_index = msg.data

    def on_range(self, msg):
        self.range = msg.range
        self.range_t = self._now()
        self.range_n += 1

    def tick(self):
        now = self._now()
        if now <= 0.0:
            return
        if self.logic is None:
            self.logic = DriveLogic(now)
            self.t_prev = now
        dt, self.t_prev = now - self.t_prev, now
        if self.go_pending:
            self.logic.start(now)
            self.go_pending = False
        valid = self.valid and now - self.valid_t < S.LANE_LOST_TIMEOUT
        rng = self.range if now - self.range_t < S.ULTRASONIC_TIMEOUT_S else None
        speed = self.speed if now - self.speed_t < 0.5 else None
        travelled = self.travelled if self.last_xy is not None else None
        pose = self.pose
        steer, throttle, state = self.logic.update(now, valid, self.offset, rng, dt,
                                                 self.lane_index, self.heading, speed,
                                                 travelled, pose,
                                                 self.yaw_rate if now - self.speed_t < 0.5 else None,
                                                 self.range_n,
                                                 self.cam_stamp)

        cmd = AckermannDriveStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = "base_link"
        cmd.drive.steering_angle = float(steer)
        cmd.drive.speed = float(throttle)
        self.pub.publish(cmd)
        self.pub_state.publish(String(data=state))
        if self.logic.lane is not None:
            self.pub_lane.publish(Int32(data=self.logic.lane))
        self.pub_trim.publish(Float32(data=float(self.logic.trim)))
        self.pub_cam_age.publish(Float32(data=float(self.logic.cam_age if self.logic.cam_age is not None else -1.0)))

        if S.AUTO_TRIM and int(now) != int(now - dt):
            age = self.logic.cam_age
            self.get_logger().info(f"auto-trim {self.logic.trim:+.2f} deg ({self.logic.trim_acc:.1f} s), camera age "
                                   + (f"{age * 1000:.0f} ms" if age is not None else f"fixed {S.CAM_DELAY_S * 1000:.0f} ms"))
        if state != self.last_state:
            extra = f" ({self.logic.direction}, lane {self.logic.lane})" if state == "CHANGING" else ""
            if self.last_state == "CHANGING":
                extra = (f" (lane change: {self.logic.last_arrival}; now lane {self.logic.lane}; "
                         f"rejected camera jumps so far {self.logic.rejected})")
            self.get_logger().info(f"state -> {state}{extra}, range={rng if rng is None else round(rng, 2)} m")
            self.last_state = state


def main():
    rclpy.init()
    node = DriveController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
