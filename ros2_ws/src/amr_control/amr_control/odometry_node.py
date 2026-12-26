import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Int64MultiArray
from tf2_ros import TransformBroadcaster

from amr_control import settings as S
from amr_control.odometry_logic import OdometryLogic


class OdometryNode(Node):
    def __init__(self):
        super().__init__("odometry")
        self.latest_ticks = None
        self.yaw_rate = 0.0
        self.imu_t = -1e9
        self.t_prev = self._now()

        self.create_subscription(Int64MultiArray, S.TOPIC_WHEEL_TICKS, self.on_ticks, 20)
        self.create_subscription(Imu, S.TOPIC_IMU, self.on_imu, 50)
        self.pub = self.create_publisher(Odometry, S.TOPIC_ODOM, 20)
        self.tf = TransformBroadcaster(self) if S.ODOM_PUBLISH_TF else None

        if S.ENCODER_TICKS_PER_REV is None or S.WHEEL_DIAMETER is None:
            self.get_logger().warn("ENCODER_TICKS_PER_REV / WHEEL_DIAMETER not set -> odometry idle.")
            self.logic = None
            return

        self.logic = OdometryLogic(
            wheel_diameter=S.WHEEL_DIAMETER,
            ticks_per_rev=S.ENCODER_TICKS_PER_REV,
            wheel_track=S.WHEEL_BASE_TRACK,
            stationary_tick_eps=S.ODOM_STATIONARY_TICK_EPS,
            still_time=S.ODOM_STILL_TIME,
        )
        self.create_timer(1.0 / S.ODOM_RATE_HZ, self.tick)
        self.get_logger().info(
            f"odometry ready at {S.ODOM_RATE_HZ} Hz "
            f"(D={S.WHEEL_DIAMETER} m, TPR={S.ENCODER_TICKS_PER_REV}, "
            f"m/tick={self.logic.m_per_tick:.6f})")

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_ticks(self, msg):
        if len(msg.data) >= 2:
            self.latest_ticks = (int(msg.data[0]), int(msg.data[1]))

    def on_imu(self, msg):
        self.yaw_rate = float(msg.angular_velocity.z)
        self.imu_t = self._now()

    def tick(self):
        if self.logic is None:
            return
        now = self._now()
        dt = now - self.t_prev
        self.t_prev = now

        if self.latest_ticks is not None:
            imu_valid = (now - self.imu_t) < S.ODOM_IMU_TIMEOUT
            self.logic.update(
                self.latest_ticks[0],
                self.latest_ticks[1],
                self.yaw_rate,
                dt,
                imu_valid=imu_valid,
            )

        self.publish()

    def publish(self):
        now = self.get_clock().now().to_msg()
        x, y, th = self.logic.x, self.logic.y, self.logic.theta
        qz, qw = math.sin(th / 2.0), math.cos(th / 2.0)

        o = Odometry()
        o.header.stamp = now
        o.header.frame_id = S.FRAME_ODOM
        o.child_frame_id = S.FRAME_BASE
        o.pose.pose.position.x = x
        o.pose.pose.position.y = y
        o.pose.pose.orientation.z = qz
        o.pose.pose.orientation.w = qw
        o.pose.covariance[0] = 0.02
        o.pose.covariance[7] = 0.02
        o.pose.covariance[35] = 0.01

        o.twist.twist.linear.x = self.logic.v
        o.twist.twist.angular.z = self.logic.w
        o.twist.covariance[0] = 0.01
        o.twist.covariance[35] = S.IMU_GYRO_Z_VARIANCE
        self.pub.publish(o)

        if self.tf:
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = S.FRAME_ODOM
            t.child_frame_id = S.FRAME_BASE
            t.transform.translation.x = x
            t.transform.translation.y = y
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            self.tf.sendTransform(t)


def main():
    rclpy.init()
    node = OdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
