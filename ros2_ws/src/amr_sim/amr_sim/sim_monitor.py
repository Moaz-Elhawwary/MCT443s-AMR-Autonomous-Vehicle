import csv
import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray

from amr_control import settings as S

TAPE_HALF = 0.0095
WHEEL_HALF_W = 0.02
FRONT_EDGE = 0.28
BODY = (-0.05, 0.28, 0.13)
BOX_HALF = 0.125


class SimMonitor(Node):
    def __init__(self):
        super().__init__("sim_monitor")
        self.task = self.declare_parameter("task", 2).value
        self.y0 = self.declare_parameter("start_y", 0.0).value
        self.track_rear = self.declare_parameter("track_rear", 0.22).value
        self.track_front = self.declare_parameter("track_front", 0.19).value
        self.tapes = [0.0, 0.4] if self.task == 1 else [0.0, 0.4, 0.8]
        self.obstacles = []
        self.centres = [(a + b) / 2 for a, b in zip(self.tapes, self.tapes[1:])]
        self.state = "?"
        self.rows, self.touching = [], set()
        self.touch_per_tape = [0] * len(self.tapes)
        self.t_move = None
        self.t_end = None
        self.min_clear = math.inf
        self.collided = False
        self.reported = False
        self.stopped_since = None
        self.create_subscription(Odometry, "/sim/ground_truth", self.on_gt, 50)
        self.create_subscription(String, S.TOPIC_STATE, self.on_state, 10)
        self.create_subscription(TFMessage, "/sim/poses", self.on_poses, 10)
        self.seen_obstacles = set()
        self.pub_obs = self.create_publisher(
            MarkerArray, "/sim/obstacles",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.csv = f"/tmp/amr_sim_task{self.task}_{time.strftime('%H%M%S')}.csv"

    def on_poses(self, msg):
        obs = []
        for tf in msg.transforms:
            if tf.child_frame_id.startswith("obstacle"):
                p = tf.transform.translation
                obs.append((p.x, p.y))
                self.seen_obstacles.add(tf.child_frame_id)
        self.obstacles = obs
        key = [(round(x, 3), round(y, 3)) for x, y in obs]
        if key == getattr(self, "_obs_sent", None):
            return
        self._obs_sent = key
        ma = MarkerArray()
        clear = Marker()
        clear.header.frame_id = "track"
        clear.action = Marker.DELETEALL
        ma.markers.append(clear)
        for i, (x, y) in enumerate(obs):
            m = Marker()
            m.header.frame_id = "track"
            m.ns, m.id, m.type, m.action = "obstacles", i, Marker.CUBE, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, 0.15
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 2 * BOX_HALF
            m.scale.z = 0.30
            m.color.r, m.color.g, m.color.b, m.color.a = 0.75, 0.55, 0.3, 0.9
            ma.markers.append(m)
        self.pub_obs.publish(ma)

    def on_state(self, msg):
        self.state = msg.data

    def on_gt(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        x, y = p.x, p.y + self.y0
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        v = msg.twist.twist.linear.x
        if self.t_move is None and abs(v) > 0.01 and self.state in ("FOLLOW", "CHANGING"):
            self.t_move = t
        c, s = math.cos(yaw), math.sin(yaw)
        lane_err = min((y - lc for lc in self.centres), key=abs)
        now_touch = set()
        for wx in (0.0, S.WHEELBASE_M):
            for side in (1, -1):
                tr = self.track_rear if wx == 0.0 else self.track_front
                wy = y + s * wx + c * side * tr / 2
                for i, ty in enumerate(self.tapes):
                    if abs(wy - ty) < TAPE_HALF + WHEEL_HALF_W and -0.5 < x < 10.0:
                        now_touch.add((wx, side, i))
        for (_, _, i) in now_touch - self.touching:
            self.touch_per_tape[i] += 1
        self.touching = now_touch
        for ox, oy in self.obstacles:
            dx = max(0.0, abs((x + c * (BODY[0] + BODY[1]) / 2) - ox) - BOX_HALF - (BODY[1] - BODY[0]) / 2)
            dy = max(0.0, abs((y + s * (BODY[0] + BODY[1]) / 2) - oy) - BOX_HALF - BODY[2])
            d = math.hypot(dx, dy)
            self.min_clear = min(self.min_clear, d)
            if d == 0.0:
                self.collided = True
        self.rows.append((round(t, 3), round(x, 4), round(y, 4), round(math.degrees(yaw), 2),
                          round(v, 3), round(lane_err, 4), self.state, len(now_touch)))
        if self.state in ("DONE", "OBSTACLE_STOP", "LANE_LOST", "SENSOR_FAULT") and abs(v) < 0.005:
            self.stopped_since = self.stopped_since or t
            if t - self.stopped_since > 1.0 and not self.reported:
                self.t_end = self.stopped_since
                self.report()
        else:
            self.stopped_since = None

    def report(self):
        self.reported = True
        if not self.rows:
            return
        with open(self.csv, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "x", "y", "yaw_deg", "v", "lane_err", "state", "wheels_on_tape"])
            w.writerows(self.rows)
        moving = [r for r in self.rows if abs(r[4]) > 0.01]
        errs = [r[5] for r in moving] or [0.0]
        x_end = self.rows[-1][1]
        dur = (self.t_end - self.t_move) if (self.t_end and self.t_move) else float("nan")
        lines = [
            f"==== SIM RESULT task {self.task}: final state {self.state} ====",
            f"stopped at base_link x = {x_end:.2f} m, front edge {x_end + FRONT_EDGE:.2f} m (finish 10.00 m)",
            f"time from first motion to stop: {dur:.1f} s",
            f"lane error while moving: RMS {math.sqrt(sum(e * e for e in errs) / len(errs)) * 100:.1f} cm, "
            f"max {max(abs(e) for e in errs) * 100:.1f} cm (lane changes included)",
            f"wheel-on-tape touches per tape (right..left): {self.touch_per_tape}; outer tapes: "
            f"{self.touch_per_tape[0] + self.touch_per_tape[-1]}  (3 = -1 mark; Task 2 must cross the middle tape)",
        ]
        if self.seen_obstacles:
            lines.append(f"closest approach to an obstacle: {self.min_clear * 100:.1f} cm, collision: {self.collided}")
        lines.append(f"csv: {self.csv}")
        for ln in lines:
            self.get_logger().info(ln)


def main():
    rclpy.init()
    node = SimMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if not node.reported:
            node.report()
        node.destroy_node()
        rclpy.try_shutdown()
