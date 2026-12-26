import math
import numpy as np

from amr_control import settings as S


def wrap_angles(arr):
    return (arr + np.pi) % (2.0 * np.pi) - np.pi


def _gauss(err, sigma: float):
    s = max(1e-6, float(sigma))
    return np.exp(-0.5 * (err / s) ** 2)


class MarkovParticleFilter:
    def __init__(self, seed=None, task_mode: str = None, n_particles: int = None):
        self.n = int(n_particles if n_particles is not None else S.N_PARTICLES)
        self.task_mode = (task_mode or S.TASK_MODE).lower()
        self.rng = np.random.default_rng(seed)

        self.lane_centres_y = list(S.LANE_CENTRES_Y)
        self.middle_tape_y = float(S.TAPE_Y[1]) if len(S.TAPE_Y) >= 2 else 0.4

        self.p = np.zeros((self.n, 3), dtype=float)
        self.w = np.full(self.n, 1.0 / self.n, dtype=float)
        self.reset(S.START_POSE, S.START_SIGMA)

    def reset(self, pose=None, sigma=None):
        pose = pose if pose is not None else S.START_POSE
        sigma = sigma if sigma is not None else S.START_SIGMA
        self.p = np.column_stack([
            self.rng.normal(pose[0], sigma[0], self.n),
            self.rng.normal(pose[1], sigma[1], self.n),
            wrap_angles(self.rng.normal(pose[2], sigma[2], self.n)),
        ])
        self.w = np.full(self.n, 1.0 / self.n, dtype=float)

    def reset_to_lane(self, lane_index: int):
        i = int(min(len(self.lane_centres_y) - 1, max(0, int(lane_index))))
        self.reset((S.START_POSE[0], self.lane_centres_y[i], S.START_POSE[2]), S.START_SIGMA)

    def _normalize(self):
        total = float(np.sum(self.w))
        if not math.isfinite(total) or total <= 1e-30:
            self.w.fill(1.0 / self.n)
        else:
            self.w /= total

    def predict(self, ds: float, dtheta: float):
        ds = float(ds)
        dtheta = float(dtheta)
        if abs(ds) < 1e-6 and abs(dtheta) < 1e-6:
            return

        sigma_ds = max(S.SIGMA_ODOM_DS_MIN, S.SIGMA_ODOM_DS * math.sqrt(abs(ds)))
        sigma_dth = max(
            0.002,
            math.hypot(S.SIGMA_ODOM_DTHETA * math.sqrt(abs(dtheta)), 0.5 * S.SIGMA_ODOM_DTHETA * math.sqrt(abs(ds))),
        )

        ds_noisy = ds + self.rng.normal(0.0, sigma_ds, self.n)
        dth_noisy = dtheta + self.rng.normal(0.0, sigma_dth, self.n)

        mid_theta = self.p[:, 2] + 0.5 * dth_noisy
        self.p[:, 0] += ds_noisy * np.cos(mid_theta)
        self.p[:, 1] += ds_noisy * np.sin(mid_theta)
        self.p[:, 2] = wrap_angles(self.p[:, 2] + dth_noisy)

    def correct_camera(self, lane_offset, lane_heading, lane_valid: bool, lane_index=None, lag=(0.0, 0.0)):
        if not lane_valid or lane_offset is None or not math.isfinite(lane_offset):
            return

        if lane_index is not None and 0 <= int(lane_index) < len(self.lane_centres_y):
            y_lane = self.lane_centres_y[int(lane_index)]
        elif S.LOC_FALLBACK_WITHOUT_LANE_INDEX:
            if self.task_mode == "task1" or len(self.lane_centres_y) == 1:
                y_lane = self.lane_centres_y[0]
            else:
                y_lane = np.where(self.p[:, 1] < self.middle_tape_y,
                                  self.lane_centres_y[0], self.lane_centres_y[1])
        else:
            return

        lag_ds, lag_dth = float(lag[0]), float(lag[1])
        th = self.p[:, 2] - lag_dth
        y = self.p[:, 1] - lag_ds * np.sin(th + 0.5 * lag_dth)
        off_pred = (y_lane - y) / np.cos(th) - S.LOC_CAM_LOOKAHEAD_M * np.tan(th)
        off_meas = -S.LANE_OFFSET_SIGN * float(lane_offset)
        like = 0.02 + 0.98 * _gauss(off_pred - off_meas, S.SIGMA_CAM_Y)

        if lane_heading is not None and math.isfinite(lane_heading):
            h_rad = math.radians(lane_heading) if S.LANE_HEADING_IN_DEGREES else float(lane_heading)
            theta_cam = S.LANE_HEADING_SIGN * h_rad
            dth = wrap_angles(th - theta_cam)
            like = like * (0.02 + 0.98 * _gauss(dth, S.SIGMA_CAM_THETA))

        self.w *= like
        self._normalize()

    def effective_particles(self) -> float:
        denom = float(np.sum(self.w ** 2))
        return (1.0 / denom) if denom > 1e-30 else 0.0

    def resample(self) -> bool:
        if self.effective_particles() >= S.RESAMPLE_THRESHOLD * self.n:
            return False

        step = 1.0 / self.n
        positions = (self.rng.uniform(0.0, step) + np.arange(self.n) * step)
        cumsum = np.cumsum(self.w)
        cumsum[-1] = 1.0
        idx = np.searchsorted(cumsum, positions)

        self.p = self.p[idx].copy()
        jx, jy, jth = S.RESAMPLE_JITTER
        self.p[:, 0] += self.rng.normal(0.0, jx, self.n)
        self.p[:, 1] += self.rng.normal(0.0, jy, self.n)
        self.p[:, 2] = wrap_angles(self.p[:, 2] + self.rng.normal(0.0, jth, self.n))
        self.w.fill(1.0 / self.n)
        return True

    def estimate(self):
        self._normalize()
        x = float(self.w @ self.p[:, 0])
        y = float(self.w @ self.p[:, 1])
        s = float(self.w @ np.sin(self.p[:, 2]))
        c = float(self.w @ np.cos(self.p[:, 2]))
        theta = math.atan2(s, c)

        dx = self.p[:, 0] - x
        dy = self.p[:, 1] - y
        dth = wrap_angles(self.p[:, 2] - theta)
        diff = np.column_stack([dx, dy, dth])
        cov = (diff.T * self.w) @ diff
        return x, y, theta, cov
