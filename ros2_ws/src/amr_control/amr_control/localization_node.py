import math
from collections import deque

import numpy as np

import rclpy
from geometry_msgs.msg import Pose, PoseArray, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Float32, Int32
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformBroadcaster

from amr_control import settings as S
from amr_control.localization_logic import MarkovParticleFilter


def _yaw_from_quat(qz: float, qw: float) -> float:
    return math.atan2(2.0 * qw * qz, 1.0 - 2.0 * qz * qz)


def _wrap(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class LocalizationNode(Node):
    def __init__(self):
        super().__init__("localization")
        self.pf = MarkovParticleFilter()
        self.tick_count = 0

        self.odom_prev = None
        self.odom_latest = None
        self.odom_hist = deque(maxlen=200)
        self.acc_ds = 0.0
        self.acc_dtheta = 0.0

        self.lane_offset = None
        self.lane_heading = None
        self.lane_valid = False
        self.lane_index = None
        self.started = False

        self.create_subscription(Odometry, S.TOPIC_ODOM, self.on_odom, 20)
        self.create_subscription(Float32, S.TOPIC_LANE_OFFSET, lambda m: setattr(self, "lane_offset", m.data), 10)
        self.create_subscription(Float32, S.TOPIC_LANE_HEADING, lambda m: setattr(self, "lane_heading", m.data), 10)
        self.create_subscription(Bool, S.TOPIC_LANE_VALID, lambda m: setattr(self, "lane_valid", m.data), 10)
        self.create_subscription(Int32, S.TOPIC_LANE_INDEX, lambda m: setattr(self, "lane_index", m.data), 10)

        self.pub_pose = self.create_publisher(PoseWithCovarianceStamped, S.TOPIC_ROBOT_POSE, 10)
        self.pub_particles = self.create_publisher(PoseArray, S.TOPIC_PARTICLES, 2)
        self.tf = TransformBroadcaster(self) if S.LOC_PUBLISH_MAP_TF else None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_map = self.create_publisher(MarkerArray, "/track/map", latched)
        self.pub_map.publish(self._track_markers())

        if not S.LOCALIZATION_ENABLED:
            self.get_logger().warn("LOCALIZATION_ENABLED = False -> localization idle.")
            return
        self.create_timer(1.0 / S.LOC_RATE_HZ, self.tick)
        self.get_logger().info(
            f"localization ready: {self.pf.n} particles at {S.LOC_RATE_HZ} Hz "
            f"(mode={self.pf.task_mode}, map_tf={S.LOC_PUBLISH_MAP_TF})")

    def _track_markers(self):
        tapes = list(S.TAPE_Y[:2] if self.pf.task_mode == "task1" else S.TAPE_Y)
        out = MarkerArray()

        def line(mid, pts, rgb, width):
            m = Marker()
            m.header.frame_id = S.FRAME_MAP
            m.ns, m.id, m.type, m.action = "track", mid, Marker.LINE_STRIP, Marker.ADD
            m.scale.x = width
            m.color.r, m.color.g, m.color.b, m.color.a = (*rgb, 1.0)
            m.pose.orientation.w = 1.0
            for x, y in pts:
                p = Pose().position
                p.x, p.y = float(x), float(y)
                m.points.append(p)
            out.markers.append(m)

        for i, y in enumerate(tapes):
            line(i, [(0.0, y), (S.TRACK_LENGTH, y)], (0.1, 0.1, 0.1), 0.019)
        lo, hi = min(tapes) - 0.1, max(tapes) + 0.1
        line(10, [(0.0, lo), (0.0, hi)], (0.1, 0.7, 0.2), 0.02)
        line(11, [(S.TRACK_LENGTH, lo), (S.TRACK_LENGTH, hi)], (0.85, 0.15, 0.15), 0.02)
        return out

    def on_odom(self, msg):
        ox = float(msg.pose.pose.position.x)
        oy = float(msg.pose.pose.position.y)
        oth = _yaw_from_quat(msg.pose.pose.orientation.z, msg.pose.pose.orientation.w)
        if self.odom_prev is not None:
            px, py, pth = self.odom_prev
            dx, dy = ox - px, oy - py
            dth = _wrap(oth - pth)
            mid = pth + 0.5 * dth
            ds = dx * math.cos(mid) + dy * math.sin(mid)
            self.acc_ds += ds
            self.acc_dtheta += dth
        self.odom_prev = (ox, oy, oth)
        self.odom_hist.append((self.get_clock().now().nanoseconds * 1e-9, ox, oy, oth))
        self.odom_latest = (ox, oy, oth)

    def _lag(self):
        if len(self.odom_hist) < 2 or S.LOC_CAM_DELAY_S <= 0:
            return (0.0, 0.0)
        t_now = self.odom_hist[-1][0]
        past = self.odom_hist[0]
        for h in self.odom_hist:
            if h[0] > t_now - S.LOC_CAM_DELAY_S:
                break
            past = h
        _, ax, ay, ath = past
        _, bx, by, bth = self.odom_hist[-1]
        return (math.hypot(bx - ax, by - ay), _wrap(bth - ath))

    def tick(self):
        ds, dth = self.acc_ds, self.acc_dtheta
        self.acc_ds, self.acc_dtheta = 0.0, 0.0
        if not self.started:
            if self.lane_index is None:
                return
            self.pf.reset_to_lane(self.lane_index)
            self.started = True
            self.get_logger().info(f"localization starts in lane {self.lane_index} "
                                   f"(y = {self.pf.lane_centres_y[min(self.lane_index, len(self.pf.lane_centres_y) - 1)]:.2f} m)")
        self.pf.predict(ds, dth)

        self.pf.correct_camera(
            lane_offset=self.lane_offset,
            lane_heading=self.lane_heading,
            lane_valid=self.lane_valid,
            lane_index=self.lane_index,
            lag=self._lag(),
        )

        self.pf.resample()

        x, y, th, cov = self.pf.estimate()
        now = self.get_clock().now().to_msg()

        msg = PoseWithCovarianceStamped()
        msg.header.stamp = now
        msg.header.frame_id = S.FRAME_MAP
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(th / 2.0)
        msg.pose.pose.orientation.w = math.cos(th / 2.0)
        c = [0.0] * 36
        c[0], c[1], c[5] = float(cov[0, 0]), float(cov[0, 1]), float(cov[0, 2])
        c[6], c[7], c[11] = float(cov[1, 0]), float(cov[1, 1]), float(cov[1, 2])
        c[30], c[31], c[35] = float(cov[2, 0]), float(cov[2, 1]), float(cov[2, 2])
        msg.pose.covariance = c
        self.pub_pose.publish(msg)

        if self.tf is not None and self.odom_latest is not None:
            ox, oy, oth = self.odom_latest
            d_yaw = _wrap(th - oth)
            cd, sd = math.cos(d_yaw), math.sin(d_yaw)
            tx = x - (cd * ox - sd * oy)
            ty = y - (sd * ox + cd * oy)
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = S.FRAME_MAP
            t.child_frame_id = S.FRAME_ODOM
            t.transform.translation.x = tx
            t.transform.translation.y = ty
            t.transform.rotation.z = math.sin(d_yaw / 2.0)
            t.transform.rotation.w = math.cos(d_yaw / 2.0)
            self.tf.sendTransform(t)

        self.tick_count += 1
        if self.tick_count % max(1, S.LOC_PARTICLES_DIVIDER) == 0:
            pa = PoseArray()
            pa.header.stamp = now
            pa.header.frame_id = S.FRAME_MAP
            k = max(1, self.pf.n // max(1, S.LOC_PARTICLES_PUBLISHED))
            sub = self.pf.p[::k]
            hz, hw = np.sin(sub[:, 2] / 2.0).tolist(), np.cos(sub[:, 2] / 2.0).tolist()
            poses = []
            for (px, py), qz, qw in zip(sub[:, :2].tolist(), hz, hw):
                pose = Pose()
                pose.position.x, pose.position.y = px, py
                pose.orientation.z, pose.orientation.w = qz, qw
                poses.append(pose)
            pa.poses = poses
            self.pub_particles.publish(pa)


def main():
    rclpy.init()
    node = LocalizationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
