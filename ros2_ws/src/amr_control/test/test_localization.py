import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from amr_control import settings as S
from amr_control.calibrate_imu import apply_axis_map
from amr_control.localization_logic import MarkovParticleFilter
from amr_control.odometry_logic import OdometryLogic


def test_imu_axis_remap():
    axis_map = {"x": ("y", -1), "y": ("x", -1), "z": ("z", -1)}
    out = apply_axis_map((1.0, -2.0, -0.5), axis_map)
    assert math.isclose(out[0], 2.0) and math.isclose(out[1], -1.0) and math.isclose(out[2], 0.5)
    print("[PASS] IMU axis remap")


def test_odometry_straight_turn_and_zupt():
    odom = OdometryLogic(wheel_diameter=S.WHEEL_DIAMETER, ticks_per_rev=S.ENCODER_TICKS_PER_REV)
    x, y, th, v, w, ds, dth = odom.update(1000, 2000, 0.2, 0.02, imu_valid=True)
    assert x == 0.0 and y == 0.0 and th == 0.0

    for _ in range(50):
        x, y, th, v, w, ds, dth = odom.update(1000, 2000, 0.05, 0.02, imu_valid=True)
    assert x == 0.0 and y == 0.0 and th == 0.0 and v == 0.0 and w == 0.0

    expected_dist = math.pi * S.WHEEL_DIAMETER
    x, y, th, v, w, ds, dth = odom.update(1000 + S.ENCODER_TICKS_PER_REV,
                                          2000 + S.ENCODER_TICKS_PER_REV,
                                          0.0, 0.5, imu_valid=True)
    assert abs(x - expected_dist) < 1e-6 and abs(y) < 1e-6 and abs(th) < 1e-6

    odom.reset()
    odom.update(0, 0, 0.0, 0.02)
    dt = 0.02
    steps = 50
    yaw_rate = (math.pi / 2.0) / 1.0
    ticks = 0
    for _ in range(steps):
        ticks += 30
        x, y, th, v, w, ds, dth = odom.update(ticks, ticks, yaw_rate, dt, imu_valid=True)
    assert abs(th - math.pi / 2.0) < 1e-3, f"Expected pi/2, got {th}"
    assert x > 0.0 and y > 0.0
    print(f"[PASS] OdometryLogic (1-rev={expected_dist:.4f} m, 90-deg turn th={math.degrees(th):.2f} deg, ZUPT ok)")


def _run_track_sim(use_lane_index: bool):
    rng = np.random.default_rng(7)
    pf = MarkovParticleFilter(seed=42, task_mode="task2", n_particles=300)
    pf.reset_to_lane(0)

    dt = 0.05
    n_steps = 200
    true_x = np.linspace(0.0, 10.0, n_steps)
    true_y = np.full(n_steps, 0.20)
    for i, x in enumerate(true_x):
        if 3.0 <= x < 4.0:
            s = (x - 3.0) / 1.0
            true_y[i] = 0.20 + 0.40 * 0.5 * (1.0 - math.cos(math.pi * s))
        elif 4.0 <= x < 7.0:
            true_y[i] = 0.60
        elif 7.0 <= x < 8.0:
            s = (x - 7.0) / 1.0
            true_y[i] = 0.60 - 0.40 * 0.5 * (1.0 - math.cos(math.pi * s))
        elif x >= 8.0:
            true_y[i] = 0.20

    true_th = np.zeros(n_steps)
    for i in range(1, n_steps):
        true_th[i] = math.atan2(true_y[i] - true_y[i - 1], true_x[i] - true_x[i - 1])

    err_x, err_y, err_th = [], [], []
    for i in range(1, n_steps):
        ds_true = math.hypot(true_x[i] - true_x[i - 1], true_y[i] - true_y[i - 1])
        dth_true = true_th[i] - true_th[i - 1]
        ds_odom = ds_true * 0.96 + rng.normal(0.0, 0.004)
        dth_odom = dth_true + rng.normal(0.0005, 0.002)

        pf.predict(ds_odom, dth_odom)

        lane_idx = 0 if true_y[i] < 0.40 else 1
        lane_centre = S.LANE_CENTRES_Y[lane_idx]
        offset = (lane_centre - true_y[i]) + rng.normal(0.0, 0.01)
        heading = -true_th[i] + rng.normal(0.0, 0.02)
        pf.correct_camera(
            lane_offset=offset,
            lane_heading=heading,
            lane_valid=True,
            lane_index=lane_idx if use_lane_index else None,
        )

        pf.resample()
        ex, ey, eth, cov = pf.estimate()
        err_x.append(ex - true_x[i])
        err_y.append(ey - true_y[i])
        err_th.append((eth - true_th[i] + math.pi) % (2 * math.pi) - math.pi)
        assert cov.shape == (3, 3) and cov[0, 0] >= 0.0 and cov[1, 1] >= 0.0

    rmse_x = math.sqrt(float(np.mean(np.square(err_x))))
    rmse_y = math.sqrt(float(np.mean(np.square(err_y))))
    rmse_th = math.sqrt(float(np.mean(np.square(err_th))))
    label = "with /lane/index" if use_lane_index else "fallback without /lane/index"
    print(f"[PASS] Markov PF Task 2 ({label}): RMSE_x={rmse_x*100:.1f} cm, RMSE_y={rmse_y*100:.2f} cm, RMSE_th={math.degrees(rmse_th):.2f} deg")
    assert rmse_x < 0.35, f"Longitudinal RMSE too high: {rmse_x}"
    assert rmse_y < 0.03, f"Lateral RMSE too high: {rmse_y}"
    assert rmse_th < 0.06, f"Heading RMSE too high: {rmse_th}"


def test_task1_single_lane():
    pf = MarkovParticleFilter(seed=99, task_mode="task1", n_particles=200)
    for _ in range(40):
        pf.predict(0.05, 0.0)
        pf.correct_camera(lane_offset=0.0, lane_heading=0.0, lane_valid=True, lane_index=None)
        pf.resample()
    ex, ey, eth, _ = pf.estimate()
    assert abs(ex - 2.0) < 0.15 and abs(ey - 0.2) < 0.02 and abs(eth) < 0.04
    print(f"[PASS] Markov PF Task 1 (single lane, no obstacles): est=({ex:.2f}, {ey:.2f}, {math.degrees(eth):.2f} deg)")


def test_left_lane_start():
    pf = MarkovParticleFilter(seed=5, task_mode="task2", n_particles=200)
    pf.reset_to_lane(1)
    for _ in range(40):
        pf.predict(0.05, 0.0)
        pf.correct_camera(lane_offset=0.0, lane_heading=0.0, lane_valid=True, lane_index=1)
        pf.resample()
    ex, ey, eth, _ = pf.estimate()
    assert abs(ex - 2.0) < 0.15 and abs(ey - 0.6) < 0.02, (ex, ey)
    print(f"[PASS] Markov PF left-lane start: est=({ex:.2f}, {ey:.2f})")


if __name__ == "__main__":
    test_imu_axis_remap()
    test_odometry_straight_turn_and_zupt()
    _run_track_sim(use_lane_index=True)
    _run_track_sim(use_lane_index=False)
    test_task1_single_lane()
    test_left_lane_start()
    print("ALL LOCALIZATION TESTS PASSED!")
