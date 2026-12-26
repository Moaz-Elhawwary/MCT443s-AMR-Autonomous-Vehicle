import json
import math
import os
import statistics
import time

from amr_control import i2c_bus
from amr_control import settings as S

AXES = ("x", "y", "z")


def _axis_vec(axis_name: str, sign: int):
    idx = AXES.index(axis_name)
    v = [0, 0, 0]
    v[idx] = 1 if sign >= 0 else -1
    return tuple(v)


def _cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _vec_to_axis(v):
    for i, val in enumerate(v):
        if val != 0:
            return AXES[i], (1 if val > 0 else -1)
    raise ValueError(f"Degenerate axis vector: {v}")


def apply_axis_map(raw_xyz, axis_map):
    src = {"x": raw_xyz[0], "y": raw_xyz[1], "z": raw_xyz[2]}
    out = []
    for target in ("x", "y", "z"):
        chip_axis, sign = axis_map[target]
        out.append(float(sign) * src[chip_axis])
    return tuple(out)


def load_calibration(path: str = None):
    p = os.path.expanduser(path or S.IMU_CAL_FILE)
    if not os.path.isfile(p):
        return None
    with open(p, "r", encoding="utf-8") as f:
        return json.load(f)


def main():
    if S.IMU_I2C_ADDRESS is None:
        print("ERROR: IMU_I2C_ADDRESS is None in settings.py.")
        return

    print(f"Opening MPU6050 on I2C bus {S.IMU_I2C_BUS}, address 0x{S.IMU_I2C_ADDRESS:02X}...")
    dev = i2c_bus.I2CDevice(S.IMU_I2C_BUS, S.IMU_I2C_ADDRESS)
    gyro_lsb, accel_lsb, who = i2c_bus.mpu6050_init(
        dev,
        gyro_range_dps=S.IMU_GYRO_RANGE_DPS,
        accel_range_g=S.IMU_ACCEL_RANGE_G,
        dlpf_cfg=S.IMU_DLPF_CFG,
        sample_rate_hz=S.IMU_RATE_HZ,
    )
    print(f"MPU6050 ready (WHO_AM_I = 0x{who:02X}, gyro = +/-{S.IMU_GYRO_RANGE_DPS} deg/s, DLPF = {S.IMU_DLPF_CFG}).\n")

    input("STEP 1/3: Place the robot FLAT and STILL on the floor/table, then press Enter...")
    print("Sampling for 3.0 seconds — do not touch the robot...")
    acc_samples = [[], [], []]
    gyro_samples = [[], [], []]
    t0 = time.monotonic()
    while time.monotonic() - t0 < 3.0:
        acc, gyro, _ = i2c_bus.mpu6050_read_raw(dev)
        for i in range(3):
            acc_samples[i].append(acc[i] / accel_lsb)
            gyro_samples[i].append(gyro[i] / gyro_lsb)
        time.sleep(0.01)

    acc_mean = [statistics.mean(s) for s in acc_samples]
    gyro_bias_dps = [statistics.mean(s) for s in gyro_samples]
    gyro_std_dps = [statistics.stdev(s) if len(s) > 1 else 0.0 for s in gyro_samples]

    up_idx = max(range(3), key=lambda i: abs(acc_mean[i]))
    up_axis = AXES[up_idx]
    up_sign_from_grav = 1 if acc_mean[up_idx] >= 0 else -1
    print(f"  Stationary accel (g): x={acc_mean[0]:+.3f}, y={acc_mean[1]:+.3f}, z={acc_mean[2]:+.3f}")
    print(f"  Detected vertical axis from gravity: {'+' if up_sign_from_grav > 0 else '-'}{up_axis}")
    print(f"  Gyro biases (deg/s):  x={gyro_bias_dps[0]:+.3f}, y={gyro_bias_dps[1]:+.3f}, z={gyro_bias_dps[2]:+.3f}\n")

    input("STEP 2/3: Press Enter, then smoothly rotate the robot LEFT (counter-clockwise) by ~90 deg within 3 s...")
    print("Recording rotation for 3.0 seconds — rotate LEFT (CCW) now...")
    angle_deg = [0.0, 0.0, 0.0]
    t_prev = time.monotonic()
    t0 = t_prev
    while time.monotonic() - t0 < 3.0:
        now = time.monotonic()
        dt = now - t_prev
        t_prev = now
        _, gyro, _ = i2c_bus.mpu6050_read_raw(dev)
        for i in range(3):
            rate = gyro[i] / gyro_lsb - gyro_bias_dps[i]
            angle_deg[i] += rate * dt
        time.sleep(0.01)

    yaw_idx = max(range(3), key=lambda i: abs(angle_deg[i]))
    if abs(angle_deg[yaw_idx]) < 15.0:
        print("WARNING: Very small rotation detected (<15 deg). Falling back to gravity UP axis.")
        yaw_idx = up_idx
        yaw_sign = up_sign_from_grav
    else:
        yaw_sign = 1 if angle_deg[yaw_idx] >= 0 else -1
    z_axis = AXES[yaw_idx]
    z_sign = yaw_sign
    print(f"  Integrated angles (deg): x={angle_deg[0]:+.1f}, y={angle_deg[1]:+.1f}, z={angle_deg[2]:+.1f}")
    print(f"  Confirmed robot +Z (UP / CCW yaw) = {'+' if z_sign > 0 else '-'}{z_axis}\n")

    input("STEP 3/3: Lift the FRONT (nose) of the robot UP by ~30-45 deg, hold it steady, then press Enter...")
    print("Sampling tilted attitude for 1.5 seconds...")
    tilt_acc = [[], [], []]
    t0 = time.monotonic()
    while time.monotonic() - t0 < 1.5:
        acc, _, _ = i2c_bus.mpu6050_read_raw(dev)
        for i in range(3):
            tilt_acc[i].append(acc[i] / accel_lsb)
        time.sleep(0.01)

    tilt_mean = [statistics.mean(s) for s in tilt_acc]
    horiz_indices = [i for i in range(3) if i != yaw_idx]
    deltas = {i: tilt_mean[i] - acc_mean[i] for i in horiz_indices}
    fwd_idx = max(horiz_indices, key=lambda i: abs(deltas[i]))
    x_axis = AXES[fwd_idx]
    x_sign = 1 if deltas[fwd_idx] < 0 else -1

    z_vec = _axis_vec(z_axis, z_sign)
    x_vec = _axis_vec(x_axis, x_sign)
    y_vec = _cross(z_vec, x_vec)
    y_axis, y_sign = _vec_to_axis(y_vec)

    axis_map = {
        "x": [x_axis, x_sign],
        "y": [y_axis, y_sign],
        "z": [z_axis, z_sign],
    }
    gyro_z_std_rad = math.radians(gyro_std_dps[yaw_idx])

    cal_data = {
        "i2c_bus": S.IMU_I2C_BUS,
        "i2c_address": S.IMU_I2C_ADDRESS,
        "gyro_range_dps": S.IMU_GYRO_RANGE_DPS,
        "accel_range_g": S.IMU_ACCEL_RANGE_G,
        "dlpf_cfg": S.IMU_DLPF_CFG,
        "axis_map": axis_map,
        "gyro_bias_dps": gyro_bias_dps,
        "gyro_z_std_rad_s": gyro_z_std_rad,
    }

    cal_path = os.path.expanduser(S.IMU_CAL_FILE)
    with open(cal_path, "w", encoding="utf-8") as f:
        json.dump(cal_data, f, indent=2)

    dev.close()

    print("\n================ CALIBRATION COMPLETE ================")
    print(f"Saved automatically to: {cal_path}")
    print(f"Measured gyro Z noise std: {gyro_z_std_rad:.5f} rad/s ({gyro_std_dps[yaw_idx]:.3f} deg/s)")
    print("\nOptional — copy into amr_control/settings.py:")
    print("IMU_AXIS_MAP = {")
    print(f'    "x": ("{x_axis}", {x_sign:+d}),')
    print(f'    "y": ("{y_axis}", {y_sign:+d}),')
    print(f'    "z": ("{z_axis}", {z_sign:+d}),')
    print("}")
    print("======================================================")


if __name__ == "__main__":
    main()
