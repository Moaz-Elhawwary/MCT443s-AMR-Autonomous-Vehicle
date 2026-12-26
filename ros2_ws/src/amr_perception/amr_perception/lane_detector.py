import math
import time

import cv2
import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Bool, ColorRGBA, Float32, Header, Int32
from visualization_msgs.msg import Marker, MarkerArray

from amr_perception.lane_core import LaneDetector, LaneParams


_TO_GRAY = {"mono8": None, "8uc1": None,
            "rgb8": cv2.COLOR_RGB2GRAY, "bgr8": cv2.COLOR_BGR2GRAY,
            "rgba8": cv2.COLOR_RGBA2GRAY, "bgra8": cv2.COLOR_BGRA2GRAY,
            "yuv422_yuy2": cv2.COLOR_YUV2GRAY_YUY2, "yuv422": cv2.COLOR_YUV2GRAY_UYVY}


def _color(r, g, b, a=1.0):
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


class LaneDetectorNode(Node):
    def __init__(self):
        super().__init__("lane_detector")
        d = LaneParams()
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("frame_id", "base_link")
        self.declare_parameter("src_px", [180.0, 300.0, 460.0, 300.0, 600.0, 470.0, 40.0, 470.0])
        self.declare_parameter("floor_xy", [0.70, 0.20, 0.70, -0.20, 0.25, -0.20, 0.25, 0.20])
        for name, val in vars(d).items():
            self.declare_parameter(name, val)
        self.declare_parameter("offset_bias_m", 0.0)
        self.declare_parameter("heading_bias_deg", 0.0)
        self.declare_parameter("debug_image", True)
        self.declare_parameter("debug_every_n", 3)
        self.declare_parameter("jpeg_quality", 60)

        params = LaneParams(**{k: self.get_parameter(k).value for k in vars(d)})
        src = list(self.get_parameter("src_px").value)
        flr = list(self.get_parameter("floor_xy").value)
        self.det = LaneDetector(params, src, flr)
        self.frame_id = self.get_parameter("frame_id").value
        self.debug = bool(self.get_parameter("debug_image").value)
        self.debug_n = max(1, int(self.get_parameter("debug_every_n").value))
        self.jpeg_q = int(self.get_parameter("jpeg_quality").value)
        self.off_bias = float(self.get_parameter("offset_bias_m").value)
        self.head_bias = math.radians(float(self.get_parameter("heading_bias_deg").value))

        self.bridge = CvBridge()
        topic = self.get_parameter("image_topic").value
        self.sub = self.create_subscription(Image, topic, self.on_image,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST))
        self.pub_off = self.create_publisher(Float32, "/lane/offset", 10)
        self.pub_head = self.create_publisher(Float32, "/lane/heading", 10)
        self.pub_stamp = self.create_publisher(Header, "/lane/stamp", 10)
        self.pub_valid = self.create_publisher(Bool, "/lane/valid", 10)
        self.pub_index = self.create_publisher(Int32, "/lane/index", 10)
        self.pub_mk = self.create_publisher(MarkerArray, "/lane/markers", 10)
        self.pub_dbg = self.create_publisher(CompressedImage, "/lane/debug_image/compressed", 2)

        self.n = 0
        self.t_last = time.monotonic()
        self.proc_ms = 0.0
        self.get_logger().info(
            f"lane_detector on {topic}; BEV {self.det.bev_w}x{self.det.bev_h} px, "
            f"mode={params.threshold_mode}, lane_width={params.lane_width} m")

    def on_image(self, msg: Image):
        t0 = time.monotonic()
        try:
            frame = self.to_gray(msg)
        except Exception as e:
            self.get_logger().error(f"cv_bridge: {e}", throttle_duration_sec=2.0)
            return
        res = self.det.process(frame)

        self.pub_valid.publish(Bool(data=res.valid))
        self.pub_index.publish(Int32(data=res.lane_index))
        if res.crossed:
            self.get_logger().info(f"crossed {'left' if res.crossed > 0 else 'right'} "
                                   f"-> lane {res.lane_index}")
        if res.valid:
            self.pub_off.publish(Float32(data=res.offset - self.off_bias))
            self.pub_head.publish(Float32(data=res.heading - self.head_bias))
            self.pub_stamp.publish(msg.header)
        self.pub_mk.publish(self.make_markers(res, msg.header.stamp))

        self.n += 1
        if self.debug and self.n % self.debug_n == 0 and self.pub_dbg.get_subscription_count() > 0:
            img = self.det.draw_debug(frame, res, self.off_bias, self.head_bias)
            ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_q])
            if ok:
                out = CompressedImage()
                out.header = msg.header
                out.format = "jpeg"
                out.data = buf.tobytes()
                self.pub_dbg.publish(out)

        self.proc_ms = 0.9 * self.proc_ms + 0.1 * (time.monotonic() - t0) * 1000.0
        now = time.monotonic()
        if now - self.t_last > 5.0:
            self.get_logger().info(
                f"{self.n / (now - self.t_last):.1f} fps, {self.proc_ms:.1f} ms/frame, "
                f"valid={res.valid}, offset={res.offset * 100:+.1f} cm")
            self.n, self.t_last = 0, now

    def to_gray(self, msg: Image) -> np.ndarray:
        enc = msg.encoding.lower()
        if enc in _TO_GRAY:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
            return img if _TO_GRAY[enc] is None else cv2.cvtColor(img, _TO_GRAY[enc])
        return self.bridge.imgmsg_to_cv2(msg, desired_encoding="mono8")

    def make_markers(self, res, stamp) -> MarkerArray:
        p = self.det.p
        arr = MarkerArray()
        life = Duration(sec=0, nanosec=300_000_000)
        xs = np.linspace(p.bev_x_min, p.bev_x_max, 20)

        lines = [(0, "left", res.left, _color(0.2, 0.6, 1.0)),
                 (1, "right", res.right, _color(1.0, 0.8, 0.0)),
                 (2, "center", res.center, _color(0.1, 1.0, 0.2))]
        for mid, ns, coef, col in lines:
            m = Marker()
            m.header.frame_id = self.frame_id
            m.ns, m.id = ns, mid
            if coef is None:
                m.action = Marker.DELETE
            else:
                m.type, m.action = Marker.LINE_STRIP, Marker.ADD
                m.scale.x = p.tape_width if ns != "center" else 0.01
                m.color = col
                m.pose.orientation.w = 1.0
                m.lifetime = life
                ys = np.polyval(coef, xs)
                m.points = [Point(x=float(x), y=float(y), z=0.0) for x, y in zip(xs, ys)]
            arr.markers.append(m)

        tgt = Marker()
        tgt.header.frame_id = self.frame_id
        tgt.ns, tgt.id = "target", 3
        if res.valid:
            tgt.type, tgt.action = Marker.SPHERE, Marker.ADD
            tgt.pose.position.x = float(p.lookahead)
            tgt.pose.position.y = float(res.offset)
            tgt.pose.orientation.w = 1.0
            tgt.scale.x = tgt.scale.y = tgt.scale.z = 0.03
            tgt.color = _color(1.0, 0.1, 0.1)
            tgt.lifetime = life
        else:
            tgt.action = Marker.DELETE
        arr.markers.append(tgt)
        return arr


def main():
    rclpy.init()
    node = LaneDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
