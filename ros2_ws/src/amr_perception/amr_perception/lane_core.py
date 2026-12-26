import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import cv2
import numpy as np


@dataclass
class LaneParams:
    bev_x_min: float = 0.15
    bev_x_max: float = 0.95
    bev_y_half: float = 0.50
    bev_res: float = 0.0025

    threshold_mode: str = "otsu"
    dark_thresh: int = 80
    adaptive_block: int = 41
    adaptive_c: int = 15
    blackhat_width: float = 0.06
    blackhat_thresh: int = 25
    pair_tolerance: float = 0.20
    highlight_clip: float = 15.0

    tape_width: float = 0.019
    n_windows: int = 10
    window_half_width: float = 0.05
    min_window_pixels: int = 15
    min_line_pixels: int = 120
    min_peak_frac: float = 0.25
    poly_order: int = 1

    lane_width: float = 0.40
    lookahead: float = 0.35
    smoothing: float = 0.5
    heading_smoothing: float = 0.7
    max_lost_frames: int = 5

    n_lanes: int = 2
    start_lane: int = 0


@dataclass
class LaneResult:
    valid: bool = False
    offset: float = 0.0
    heading: float = 0.0
    width: float = float("nan")
    lane_index: int = 0
    crossed: int = 0
    left: Optional[np.ndarray] = None
    right: Optional[np.ndarray] = None
    center: Optional[np.ndarray] = None
    bev_binary: Optional[np.ndarray] = None
    windows: List[Tuple[int, int, int, int]] = field(default_factory=list)
    left_px: Optional[Tuple[np.ndarray, np.ndarray]] = None
    right_px: Optional[Tuple[np.ndarray, np.ndarray]] = None


class LaneDetector:
    def __init__(self, params: LaneParams, src_px, floor_xy):
        self.p = params
        src = np.asarray(src_px, dtype=np.float32).reshape(4, 2)
        dst = np.asarray(floor_xy, dtype=np.float32).reshape(4, 2)
        self.H_img2floor = cv2.getPerspectiveTransform(src, dst)
        self.H_floor2img = np.linalg.inv(self.H_img2floor)

        p = self.p
        self.bev_w = int(round(2 * p.bev_y_half / p.bev_res))
        self.bev_h = int(round((p.bev_x_max - p.bev_x_min) / p.bev_res))
        r = p.bev_res
        self.M_floor2bev = np.array(
            [[0.0, -1.0 / r, p.bev_y_half / r],
             [-1.0 / r, 0.0, p.bev_x_max / r],
             [0.0, 0.0, 1.0]])
        self.H_img2bev = self.M_floor2bev @ self.H_img2floor

        self._center_prev: Optional[np.ndarray] = None
        self._lost = 0
        self.lane_index = int(params.start_lane)

    def bev_to_floor(self, u, v):
        p = self.p
        return p.bev_x_max - v * p.bev_res, p.bev_y_half - u * p.bev_res

    def floor_to_image(self, xs, ys):
        pts = np.stack([xs, ys], axis=1).astype(np.float32).reshape(-1, 1, 2)
        return cv2.perspectiveTransform(pts, self.H_floor2img).reshape(-1, 2)

    def _row_stats(self, shape):
        if getattr(self, "_rs_shape", None) != shape:
            valid = cv2.warpPerspective(np.full(shape, 255, np.uint8), self.H_img2bev, (self.bev_w, self.bev_h),
                                        flags=cv2.INTER_NEAREST, borderValue=0) > 0
            cnt = valid.sum(axis=1)
            k1 = np.maximum(0, (cnt - 1) // 2)
            k2 = np.maximum(0, cnt // 2)
            self._rs = (valid, k1, k2, cnt == 0)
            self._rs_shape = shape
        return self._rs

    def binarize(self, img: np.ndarray) -> np.ndarray:
        p = self.p
        gray = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (5, 5), 0)
        bev = cv2.warpPerspective(gray, self.H_img2bev, (self.bev_w, self.bev_h),
                                  flags=cv2.INTER_LINEAR,
                                  borderMode=cv2.BORDER_CONSTANT, borderValue=255)
        if p.highlight_clip > 0:
            valid, k1, k2, empty = self._row_stats(gray.shape)
            srt = np.sort(np.where(valid, bev.astype(np.uint16), np.uint16(256)), axis=1)
            rows = np.arange(srt.shape[0])
            cap = (srt[rows, k1].astype(np.float32) + srt[rows, k2]) / 2.0 + p.highlight_clip
            cap[empty] = 255.0
            bev = np.where(valid, np.minimum(bev, cap[:, None]), 255).astype(np.uint8)
        if p.threshold_mode == "blackhat":
            k = max(3, int(round(p.blackhat_width / p.bev_res)) | 1)
            bh = cv2.morphologyEx(bev, cv2.MORPH_BLACKHAT,
                                  cv2.getStructuringElement(cv2.MORPH_RECT, (k, 1)))
            _, binary = cv2.threshold(bh, p.blackhat_thresh, 255, cv2.THRESH_BINARY)
        elif p.threshold_mode == "adaptive":
            block = p.adaptive_block | 1
            binary = cv2.adaptiveThreshold(bev, 255, cv2.ADAPTIVE_THRESH_MEAN_C,
                                           cv2.THRESH_BINARY_INV, block, p.adaptive_c)
        elif p.threshold_mode == "fixed":
            _, binary = cv2.threshold(bev, p.dark_thresh, 255, cv2.THRESH_BINARY_INV)
        else:
            t, _ = cv2.threshold(bev, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
            t = min(t, p.dark_thresh)
            _, binary = cv2.threshold(bev, t, 255, cv2.THRESH_BINARY_INV)
        kernel = np.ones((3, 3), np.uint8)
        return cv2.morphologyEx(binary, cv2.MORPH_OPEN, kernel)

    def find_bases(self, binary: np.ndarray) -> Tuple[Optional[int], Optional[int]]:
        p = self.p
        hist = binary[binary.shape[0] // 2:, :].sum(axis=0).astype(np.float32) / 255.0
        k = max(3, int(round(2 * p.tape_width / p.bev_res)) | 1)
        hist = np.convolve(hist, np.ones(k, np.float32) / k, mode="same")
        if hist.max() < 1.0:
            return None, None
        above = hist > p.min_peak_frac * hist.max()

        centroids = []
        u = 0
        n = len(above)
        while u < n:
            if above[u]:
                start = u
                while u < n and above[u]:
                    u += 1
                cols = np.arange(start, u)
                w = hist[start:u]
                centroids.append(int(round((cols * w).sum() / w.sum())))
            else:
                u += 1

        u0 = self.bev_w / 2.0
        lefts = [c for c in centroids if c < u0]
        rights = [c for c in centroids if c >= u0]
        W = p.lane_width / p.bev_res
        best = None
        for lc in lefts:
            for rc in rights:
                err = abs((rc - lc) - W) / W
                if err <= p.pair_tolerance and (best is None or err < best[0]):
                    best = (err, lc, rc)
        if best is not None:
            return best[1], best[2]
        return (max(lefts) if lefts else None), (min(rights) if rights else None)

    def sliding_window(self, binary, base_u):
        p = self.p
        h, w = binary.shape
        win_h = max(1, h // p.n_windows)
        half = int(round(p.window_half_width / p.bev_res))
        u = base_u
        all_us, all_vs, windows = [], [], []
        for i in range(p.n_windows):
            v_hi = h - i * win_h
            v_lo = max(0, v_hi - win_h)
            windows.append((u - half, v_lo, u + half, v_hi))
            u_lo, u_hi = max(0, u - half), min(w, u + half)
            if u_hi <= u_lo:
                continue
            vv, uu = np.nonzero(binary[v_lo:v_hi, u_lo:u_hi])
            uu = uu + u_lo
            all_us.append(uu)
            all_vs.append(vv + v_lo)
            if len(uu) >= p.min_window_pixels:
                u = int(uu.mean())
        if not all_us:
            return np.array([], dtype=np.int64), np.array([], dtype=np.int64), windows
        return np.concatenate(all_us), np.concatenate(all_vs), windows

    def fit_line(self, us, vs) -> Optional[np.ndarray]:
        if len(us) < self.p.min_line_pixels:
            return None
        x, y = self.bev_to_floor(us.astype(np.float64), vs.astype(np.float64))
        if np.ptp(x) < 0.05:
            return None
        return np.polyfit(x, y, self.p.poly_order)

    def _smooth(self, center):
        p = self.p
        a = float(np.clip(p.smoothing, 0.0, 0.95))
        prev = self._center_prev
        if len(center) != 2:
            return a * prev + (1.0 - a) * center
        ah = float(np.clip(max(p.heading_smoothing, a), 0.0, 0.95))
        y_new, y_old = np.polyval(center, p.lookahead), np.polyval(prev, p.lookahead)
        y = a * y_old + (1.0 - a) * y_new
        slope = ah * prev[0] + (1.0 - ah) * center[0]
        return np.array([slope, y - slope * p.lookahead])

    def process(self, bgr: np.ndarray) -> LaneResult:
        p = self.p
        res = LaneResult()
        binary = self.binarize(bgr)
        res.bev_binary = binary

        lb, rb = self.find_bases(binary)
        if lb is not None:
            us, vs, w = self.sliding_window(binary, lb)
            res.left, res.left_px = self.fit_line(us, vs), (us, vs)
            res.windows += w
        if rb is not None:
            us, vs, w = self.sliding_window(binary, rb)
            res.right, res.right_px = self.fit_line(us, vs), (us, vs)
            res.windows += w

        if res.left is not None and res.right is not None:
            width = np.polyval(res.left, p.lookahead) - np.polyval(res.right, p.lookahead)
            res.width = float(width)
            if not (0.5 * p.lane_width < width < 1.6 * p.lane_width):
                if len(res.left_px[0]) >= len(res.right_px[0]):
                    res.right = None
                else:
                    res.left = None

        center = None
        if res.left is not None and res.right is not None:
            center = (res.left + res.right) / 2.0
        elif res.left is not None:
            center = res.left.copy()
            center[-1] -= p.lane_width / 2.0
        elif res.right is not None:
            center = res.right.copy()
            center[-1] += p.lane_width / 2.0

        if center is not None:
            if self._center_prev is not None and len(self._center_prev) == len(center):
                jump = (np.polyval(center, p.lookahead)
                        - np.polyval(self._center_prev, p.lookahead))
                if abs(jump) > 0.5 * p.lane_width:
                    res.crossed = 1 if jump > 0 else -1
                    self.lane_index = int(np.clip(self.lane_index + res.crossed,
                                                  0, max(0, p.n_lanes - 1)))
                else:
                    center = self._smooth(center)
            self._center_prev = center
            self._lost = 0
        else:
            self._lost += 1
            if self._lost <= p.max_lost_frames:
                center = self._center_prev
            else:
                self._center_prev = None

        res.lane_index = self.lane_index
        if center is not None:
            res.center = center
            res.valid = True
            res.offset = float(np.polyval(center, p.lookahead))
            res.heading = float(math.atan(np.polyval(np.polyder(center), p.lookahead)))
        return res

    def draw_debug(self, img: np.ndarray, res: LaneResult, offset_bias: float = 0.0,
                   heading_bias: float = 0.0) -> np.ndarray:
        p = self.p
        out = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR) if img.ndim == 2 else img.copy()
        xs = np.linspace(p.bev_x_min, p.bev_x_max, 25)

        corners_x = np.array([p.bev_x_min, p.bev_x_min, p.bev_x_max, p.bev_x_max])
        corners_y = np.array([p.bev_y_half, -p.bev_y_half, -p.bev_y_half, p.bev_y_half])
        poly = self.floor_to_image(corners_x, corners_y).astype(np.int32)
        cv2.polylines(out, [poly], True, (120, 120, 120), 1)

        for coef, color in ((res.left, (255, 200, 0)), (res.right, (0, 200, 255)),
                            (res.center, (0, 255, 0))):
            if coef is None:
                continue
            pts = self.floor_to_image(xs, np.polyval(coef, xs)).astype(np.int32)
            cv2.polylines(out, [pts], False, color, 2)

        if res.valid:
            tgt = self.floor_to_image(np.array([p.lookahead]),
                                      np.array([res.offset])).astype(int)[0]
            cv2.circle(out, (int(tgt[0]), int(tgt[1])), 6, (0, 0, 255), -1)
            txt = (f"offset {(res.offset - offset_bias) * 100:+.1f} cm  "
                   f"heading {math.degrees(res.heading - heading_bias):+.1f} deg")
        else:
            txt = "NO LANE"
        (tw, th), _ = cv2.getTextSize(txt, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 1)
        cv2.rectangle(out, (4, 4), (14 + tw, 14 + th), (0, 0, 0), -1)
        cv2.putText(out, txt, (9, 9 + th), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    (255, 255, 255), 1, cv2.LINE_AA)

        if res.bev_binary is not None:
            bev = cv2.cvtColor(res.bev_binary, cv2.COLOR_GRAY2BGR)
            for (u1, v1, u2, v2) in res.windows:
                cv2.rectangle(bev, (u1, v1), (u2, v2), (0, 255, 0), 1)
            inset_w = out.shape[1] // 4
            inset_h = int(bev.shape[0] * inset_w / bev.shape[1])
            inset = cv2.resize(bev, (inset_w, inset_h), interpolation=cv2.INTER_AREA)
            if inset_h < out.shape[0]:
                out[0:inset_h, -inset_w:] = inset
                cv2.rectangle(out, (out.shape[1] - inset_w, 0),
                              (out.shape[1] - 1, inset_h), (255, 255, 255), 1)
        return out
