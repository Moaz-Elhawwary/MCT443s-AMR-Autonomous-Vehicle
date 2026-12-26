import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseArray, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage, Range
from std_msgs.msg import Bool, Empty, Float32, Int32, String

from amr_control import settings as S

PORT = 8081

_lock = threading.Lock()
_raw = {}
_node = None


def _r(x, n):
    return round(float(x), n)


def _p_cmd(m):
    return {"steering_deg": _r(math.degrees(m.drive.steering_angle), 1), "throttle": _r(m.drive.speed, 2)}


def _p_odom(m):
    p = m.pose.pose
    return {"speed_mps": _r(m.twist.twist.linear.x, 2),
            "yaw_rate_dps": _r(math.degrees(m.twist.twist.angular.z), 1),
            "odom": [_r(p.position.x, 2), _r(p.position.y, 2),
                     _r(math.degrees(2 * math.atan2(p.orientation.z, p.orientation.w)), 1)]}


def _p_pose(m):
    p, c = m.pose.pose, m.pose.covariance
    th = math.degrees(2 * math.atan2(p.orientation.z, p.orientation.w))
    return {"loc": [_r(p.position.x, 3), _r(p.position.y, 3), _r(th, 1),
                    _r(math.sqrt(max(c[0], 0.0)), 3), _r(math.sqrt(max(c[7], 0.0)), 3)]}


def _p_particles(m):
    step = max(1, len(m.poses) // 150)
    return {"particles": [[_r(q.position.x, 3), _r(q.position.y, 3)] for q in m.poses[::step]]}


TOPICS = [
    ("/mission/state", String, lambda m: {"state": m.data}),
    ("/lane/offset", Float32, lambda m: {"lane_offset_cm": _r(m.data * 100, 1)}),
    ("/lane/heading", Float32, lambda m: {"lane_heading_deg": _r(math.degrees(m.data), 1)}),
    ("/lane/valid", Bool, lambda m: {"lane_valid": bool(m.data)}),
    ("/lane/index", Int32, lambda m: {"lane_index": int(m.data)}),
    ("/cmd_drive", AckermannDriveStamped, _p_cmd),
    ("/odom", Odometry, _p_odom),
    ("/ultrasonic/range", Range, lambda m: {"ultrasonic_m": _r(m.range, 2) if math.isfinite(m.range) else None}),
    ("/robot_pose", PoseWithCovarianceStamped, _p_pose),
    ("/particles", PoseArray, _p_particles),
    ("/teleop/status", String, lambda m: {"teleop": m.data}),
]
SENSOR_QOS = ("/ultrasonic/range",)
LATEST = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST)
LATEST_BE = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
POLL_S = 0.5


def _store(topic):
    def cb(data):
        with _lock:
            _raw[topic] = (data, time.monotonic())
    return cb


def live():
    now = time.monotonic()
    with _lock:
        snap = dict(_raw)
    out, age = {}, {}
    for topic, typ, parse in TOPICS:
        if topic not in snap:
            continue
        data, t = snap[topic]
        try:
            vals = parse(deserialize_message(data, typ))
        except Exception:
            continue
        out.update(vals)
        for k in vals:
            age[k] = round(now - t, 1)
    out["age_s"] = age
    img = snap.get(IMAGE_TOPIC)
    out["camera_age_s"] = round(now - img[1], 1) if img else None
    return out


def jpeg():
    with _lock:
        img = _raw.get(IMAGE_TOPIC)
    return bytes(deserialize_message(img[0], CompressedImage).data) if img else None


IMAGE_TOPIC = "/lane/debug_image/compressed"


class Bridge(Node):
    def __init__(self):
        super().__init__("panel_bridge")
        for topic, typ, _ in TOPICS:
            qos = LATEST_BE if topic in SENSOR_QOS else LATEST
            self.create_subscription(typ, topic, _store(topic), qos, raw=True)
        self.create_subscription(CompressedImage, IMAGE_TOPIC, _store(IMAGE_TOPIC), LATEST_BE, raw=True)
        self.go_pub = self.create_publisher(Empty, "/mission/go", 10)
        self.estop_pub = self.create_publisher(Empty, S.TOPIC_ESTOP, 10)

    def estop(self):
        for _ in range(3):
            self.estop_pub.publish(Empty())
        return self.estop_pub.get_subscription_count() > 0

    def go(self):
        if self.go_pub.get_subscription_count() == 0:
            return False
        self.go_pub.publish(Empty())
        return True


class Handler(BaseHTTPRequestHandler):
    timeout = 5

    def do_GET(self):
        try:
            if self.path == "/live":
                self._send(200, json.dumps(live()).encode(), "application/json")
            elif self.path.startswith("/camera.jpg"):
                data = jpeg()
                if data is None:
                    self._send(404, b"no image yet", "text/plain")
                else:
                    self._send(200, data, "image/jpeg")
            else:
                self._send(404, b"not found", "text/plain")
        except Exception:
            pass

    def do_POST(self):
        try:
            if self.path == "/estop":
                ok = _node is not None and _node.estop()
                self._send(200 if ok else 409, b"estop sent" if ok else b"no robot_driver listening", "text/plain")
            elif self.path == "/go":
                ok = _node is not None and _node.go()
                self._send(200 if ok else 409, b"go sent" if ok else b"no drive controller listening", "text/plain")
            else:
                self._send(404, b"not found", "text/plain")
        except Exception:
            pass

    def _send(self, code, body, ctype):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *_):
        pass


def main():
    global _node
    rclpy.init()
    node = _node = Bridge()
    srv = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    node.get_logger().info(f"panel_bridge serving on 127.0.0.1:{PORT}")
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    n = len(TOPICS) + 2
    try:
        while rclpy.ok():
            for _ in range(n):
                ex.spin_once(timeout_sec=0.0)
            time.sleep(POLL_S)
    except KeyboardInterrupt:
        pass
    finally:
        srv.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
