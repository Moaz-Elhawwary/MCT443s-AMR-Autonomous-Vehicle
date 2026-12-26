import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from amr_control import drive_logic as DL
from amr_control import settings as S

DT = 0.005
CTL_DT = 1 / 30
LAT_S = 0.15
NOISE_OFF = 0.006
NOISE_HD = math.radians(1.0)
WHEEL_RATE = math.radians(S.SERVO_RATE_DEG_S / S.SERVO_DEG_PER_WHEEL_DEG)
MAX_STEER = math.radians(S.STEERING_MAX_DEG)


def run(cfg, v_target, y0=0.0, psi0=0.0, change=False, secs=8.0, seed=0):
    S.STANLEY_K, S.STANLEY_HEADING_GAIN = cfg.get("K", 3.0), cfg.get("KH", 0.6)
    logic = DL.DriveLogic(0.0)
    rng = random.Random(seed)
    look = S.LANE_LOOKAHEAD_M
    x = y = 0.0
    y, psi, delta, v = y0, psi0, 0.0, 0.0
    t, next_frame, next_ctl = 0.0, 0.0, 0.0
    frames, meas = [], None
    sm_off = sm_hd = None
    v_filt, cmd, target = None, 0.0, 0.0
    hist = []
    while t < secs:
        v += max(-v_target * DT / 0.5, min(v_target * DT / 0.5, v_target - v))
        lane_y = 0.4 if (change and y > 0.2) else 0.0
        if change:
            target = -0.40 * min(1.0, max(0.0, t - 1.0)) if y <= 0.2 else 0.0
        if t >= next_frame:
            yr = lane_y - y
            off = (yr - look * math.sin(psi)) / math.cos(psi) + rng.gauss(0, NOISE_OFF)
            hd = -psi + rng.gauss(0, NOISE_HD)
            frames.append((t + LAT_S, off, hd))
            next_frame += rng.choice([0.08, 0.09, 0.1, 0.1, 0.1, 0.11, 0.12, 0.2, 0.34])
        while frames and frames[0][0] <= t:
            _, off, hd = frames.pop(0)
            if sm_off is None or abs(off - sm_off) > 0.2:
                sm_off, sm_hd = off, hd
            else:
                sm_off += (1 - cfg["smooth_off"]) * (off - sm_off)
                sm_hd += (1 - cfg["smooth_hd"]) * (hd - sm_hd)
            meas = (sm_off, sm_hd)
        if t >= next_ctl:
            raw = 0.0 if rng.random() < 0.10 else max(0.0, v * (1 + rng.gauss(0, 0.5)))
            if cfg["speed_filter"]:
                v_filt = raw if v_filt is None else v_filt + min(1.0, CTL_DT / S.SPEED_FILTER_S) * (raw - v_filt)
                v_used = v_filt
            else:
                v_used = raw
            if meas is not None:
                o, h = meas
                cmd = logic.stanley(o - target, h, v_used)
                cmd = max(-MAX_STEER, min(MAX_STEER, cmd))
            next_ctl += CTL_DT
        delta += max(-WHEEL_RATE * DT, min(WHEEL_RATE * DT, cmd - delta))
        x += v * math.cos(psi) * DT
        y += v * math.sin(psi) * DT
        psi += v / S.WHEELBASE_M * math.tan(delta) * DT
        t += DT
        hist.append((t, y, cmd))
    return hist


def score(hist, goal):
    err = [abs(y - goal) for _, y, _ in hist]
    settle = max((t for (t, _, _), e in zip(hist, err) if e >= 0.02), default=0.0)
    sign = 1 if goal >= 0 else -1
    over = max(0.0, max((y - goal) * sign for _, y, _ in hist)) if goal != 0 else \
        max(0.0, max(-math.copysign(1, hist[0][1] or -1) * y for _, y, _ in hist))
    tail = [e for (t, _, _), e in zip(hist, err) if t > hist[-1][0] - 2.0]
    rms = (sum(e * e for e in tail) / len(tail)) ** 0.5
    steer = [c for _, _, c in hist]
    sat = sum(1 for c in steer if abs(c) > 0.98 * MAX_STEER) / len(steer)
    flips = sum(1 for a, b in zip(steer[::6], steer[6::6]) if a * b < 0) / hist[-1][0]
    return settle, over, rms, sat, flips


SPEEDS = (0.11, 0.33, 0.6, 1.0)


def evaluate(cfg, seeds=(0, 1, 2)):
    out = {}
    for v in SPEEDS:
        rows = []
        for sd in seeds:
            rows.append(score(run(cfg, v, y0=-0.05, seed=sd), 0.0))
            rows.append(score(run(cfg, v, psi0=math.radians(8), seed=sd + 10), 0.0))
            rows.append(score(run(cfg, v, change=True, secs=7.0, seed=sd + 20), 0.4))
        out[v] = [sum(r[i] for r in rows) / len(rows) for i in range(5)]
    return out


def cost(res):
    return sum(st + 30 * max(0, ov - 0.02) + 300 * rms + 3 * sat + 1.5 * fl for st, ov, rms, sat, fl in res.values())


def show(name, res):
    print(f"\n{name}   (cost {cost(res):.1f})")
    print("  speed    | settle s | overshoot cm | wobble cm | at limit % | direction changes /s")
    for v, (st, ov, rms, sat, fl) in res.items():
        print(f"  {v:4.2f} m/s | {st:6.2f}   | {ov * 100:8.1f}     | {rms * 100:6.2f}    | {sat * 100:6.0f}     | {fl:5.2f}")


if __name__ == "__main__":
    old = dict(K=3.0, KH=0.6, smooth_off=0.5, smooth_hd=0.5, speed_filter=False)
    show("Stanley as driven on 14 Dec (raw speed, heading smoothing 0.5)", evaluate(old))
    best_st = min(((cost(evaluate(dict(K=k, KH=kh, smooth_off=0.5, smooth_hd=0.7,
                                       speed_filter=True))), k, kh)
                   for k in (1.0, 1.5, 2.0, 3.0) for kh in (0.6, 1.0)))
    st_cfg = dict(K=best_st[1], KH=best_st[2], smooth_off=0.5, smooth_hd=0.7, speed_filter=True)
    show(f"Stanley + speed filter + heading smoothing 0.7, best K={best_st[1]} heading={best_st[2]}",
         evaluate(st_cfg))
