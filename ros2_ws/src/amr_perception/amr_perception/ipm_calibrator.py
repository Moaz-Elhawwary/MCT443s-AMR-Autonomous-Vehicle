#!/usr/bin/env python3

import argparse

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


class Calibrator(Node):
    def __init__(self, topic):
        super().__init__("ipm_calibrator")
        self.frame = None
        self.create_subscription(CompressedImage, topic, self.cb, qos_profile_sensor_data)

    def cb(self, msg):
        buf = np.frombuffer(bytes(msg.data), np.uint8)
        img = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if img is not None:
            self.frame = img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--topic", default="/camera/image_raw/compressed")
    ap.add_argument("--floor", required=True,
                    help='4 floor points "x,y x,y x,y x,y" in metres (base_link), click order')
    ap.add_argument("--x-min", type=float, default=0.15)
    ap.add_argument("--x-max", type=float, default=0.95)
    ap.add_argument("--y-half", type=float, default=0.50)
    ap.add_argument("--res", type=float, default=0.0025)
    args, ros_args = ap.parse_known_args()

    floor = np.float32([[float(v) for v in p.split(",")] for p in args.floor.split()])
    assert floor.shape == (4, 2), "--floor needs exactly 4 x,y pairs"

    rclpy.init(args=ros_args)
    node = Calibrator(args.topic)
    clicks = []

    def on_mouse(event, u, v, *_):
        if event == cv2.EVENT_LBUTTONDOWN and len(clicks) < 4:
            clicks.append((u, v))
            print(f"point {len(clicks)}: pixel ({u}, {v}) -> floor {tuple(floor[len(clicks) - 1])}")

    cv2.namedWindow("camera")
    cv2.setMouseCallback("camera", on_mouse)
    r = args.res
    bev_w = int(round(2 * args.y_half / r))
    bev_h = int(round((args.x_max - args.x_min) / r))
    M = np.array([[0, -1 / r, args.y_half / r], [-1 / r, 0, args.x_max / r], [0, 0, 1.0]])

    print("waiting for images on", args.topic)
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.02)
        if node.frame is None:
            if cv2.waitKey(10) & 0xFF == ord("q"):
                break
            continue
        view = node.frame.copy()
        for i, (u, v) in enumerate(clicks):
            cv2.circle(view, (u, v), 5, (0, 0, 255), -1)
            cv2.putText(view, str(i + 1), (u + 6, v - 6), cv2.FONT_HERSHEY_SIMPLEX,
                        0.6, (0, 0, 255), 2)
        if len(clicks) == 4:
            cv2.polylines(view, [np.int32(clicks)], True, (0, 255, 0), 1)
            H = cv2.getPerspectiveTransform(np.float32(clicks), floor)
            bev = cv2.warpPerspective(node.frame, M @ H, (bev_w, bev_h), borderValue=(255, 255, 255))
            cv2.line(bev, (bev_w // 2, 0), (bev_w // 2, bev_h), (0, 0, 255), 1)
            cv2.imshow("bev preview (forward = up, red = robot centreline)", bev)
        cv2.imshow("camera", view)
        k = cv2.waitKey(10) & 0xFF
        if k == ord("q"):
            break
        if k == ord("c"):
            clicks.clear()
            print("cleared")
        if k == ord("s") and len(clicks) == 4:
            src = ", ".join(f"{float(c)}" for p in clicks for c in p)
            flr = ", ".join(f"{float(c)}" for p in floor for c in p)
            print("\npaste into config/lane_detector.yaml under ros__parameters:")
            print(f"    src_px: [{src}]")
            print(f"    floor_xy: [{flr}]\n")

    cv2.destroyAllWindows()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
