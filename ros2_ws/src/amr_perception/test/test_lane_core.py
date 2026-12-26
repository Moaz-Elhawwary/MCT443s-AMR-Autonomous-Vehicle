import math
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from amr_perception.lane_core import LaneDetector, LaneParams

SRC_PX = [180, 300, 460, 300, 600, 470, 40, 470]
FLOOR_XY = [0.70, 0.20, 0.70, -0.20, 0.25, -0.20, 0.25, 0.20]
RES = 0.001


def render(offset, angle_deg, tape=0.019, lane=0.40, seed=0, sides=(+1, -1)):
    rng = np.random.default_rng(seed)
    x0, x1, y0, y1 = 0.0, 1.6, -0.9, 0.9
    W, H = int((y1 - y0) / RES), int((x1 - x0) / RES)
    floor = rng.normal(185, 12, (H, W)).clip(0, 255).astype(np.uint8)
    th = math.radians(angle_deg)
    for side in sides:
        pts = []
        for x in (x0, x1):
            yc = offset + math.tan(th) * x + side * lane / 2
            u = (y1 - yc) / RES
            v = (x1 - x) / RES
            pts.append((int(u), int(v)))
        cv2.line(floor, pts[0], pts[1], 25, max(1, int(tape / RES)))
    A = np.array([[0, -RES, x1], [-RES, 0, y1], [0, 0, 1.0]])
    src = np.float32(SRC_PX).reshape(4, 2)
    dst = np.float32(FLOOR_XY).reshape(4, 2)
    H_floor2img = np.linalg.inv(cv2.getPerspectiveTransform(src, dst))
    img = cv2.warpPerspective(floor, H_floor2img @ A, (640, 480), borderValue=185)
    return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)


def run_case(offset, angle, frames=6):
    det = LaneDetector(LaneParams(), SRC_PX, FLOOR_XY)
    res = None
    for i in range(frames):
        res = det.process(render(offset, angle, seed=i))
    p = det.p
    exp_off = offset + math.tan(math.radians(angle)) * p.lookahead
    return det, res, exp_off


def test_centered():
    _, r, e = run_case(0.0, 0.0)
    assert r.valid and abs(r.offset - e) < 0.01 and abs(r.heading) < math.radians(2)


def test_offset_and_angle():
    _, r, e = run_case(0.06, 5.0)
    assert r.valid and abs(r.offset - e) < 0.015
    assert abs(math.degrees(r.heading) - 5.0) < 2.0


def test_negative():
    _, r, e = run_case(-0.08, -4.0)
    assert r.valid and abs(r.offset - e) < 0.015


def test_blackhat_mode():
    det = LaneDetector(LaneParams(threshold_mode="blackhat"), SRC_PX, FLOOR_XY)
    res = None
    for i in range(6):
        res = det.process(render(0.06, 5.0, seed=i))
    exp = 0.06 + math.tan(math.radians(5.0)) * det.p.lookahead
    assert res.valid and abs(res.offset - exp) < 0.015 and abs(res.width - 0.40) < 0.02


def test_crossing_left_three_tapes():
    det = LaneDetector(LaneParams(), SRC_PX, FLOOR_XY)
    offs, crossings = [], []
    for i, off in enumerate(np.arange(0.0, -0.40, -0.02)):
        r = det.process(render(off, 0.0, seed=i, sides=(-1, 1, 3)))
        offs.append(r.offset)
        if r.crossed:
            crossings.append((i, r.crossed))
    assert det.lane_index == 1 and len(crossings) == 1 and crossings[0][1] == +1
    i = crossings[0][0]
    assert offs[i] - offs[i - 1] > 0.30
    assert abs(offs[-1] - (-0.38 + 0.40)) < 0.03


if __name__ == "__main__":
    for off, ang in [(0.0, 0.0), (0.06, 5.0), (-0.08, -4.0), (0.15, 0.0)]:
        det, r, e = run_case(off, ang)
        print(f"case off={off:+.2f} ang={ang:+.1f}: valid={r.valid} "
              f"offset={r.offset:+.4f} (exp {e:+.4f}) heading={math.degrees(r.heading):+.2f} deg "
              f"width={r.width:.3f} L={r.left is not None} R={r.right is not None}")
    det, r, _ = run_case(0.06, 5.0)
    cv2.imwrite("/tmp/lane_debug.png", det.draw_debug(render(0.06, 5.0), r))
    print("wrote /tmp/lane_debug.png")
