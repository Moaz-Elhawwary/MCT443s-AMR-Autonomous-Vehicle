import math


def wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


MAX_TICKS_PER_S = 6225
MAX_BACK_TICKS = 500

class OdometryLogic:
    def __init__(
        self,
        wheel_diameter: float,
        ticks_per_rev: float,
        wheel_track: float = None,
        stationary_tick_eps: int = 0,
        still_time: float = 0.2,
        speed_window: float = 0.1,
    ):
        if wheel_diameter <= 0 or ticks_per_rev <= 0:
            raise ValueError("wheel_diameter and ticks_per_rev must be positive")
        self.m_per_tick = math.pi * float(wheel_diameter) / float(ticks_per_rev)
        self.wheel_track = float(wheel_track) if wheel_track else None
        self.stationary_tick_eps = int(stationary_tick_eps)
        self.still_time = float(still_time)
        self.speed_window = float(speed_window)
        self.no_tick_t = self.still_time
        self.hist = []

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.v = 0.0
        self.w = 0.0
        self.prev_ticks = None

    def reset(self, x: float = 0.0, y: float = 0.0, theta: float = 0.0):
        self.x = float(x)
        self.y = float(y)
        self.theta = wrap_angle(float(theta))
        self.v = 0.0
        self.w = 0.0
        self.prev_ticks = None
        self.no_tick_t = self.still_time
        self.hist = []

    def update(self, left_ticks: int, right_ticks: int, imu_yaw_rate: float, dt: float,
               imu_valid: bool = True):
        if self.prev_ticks is None:
            self.prev_ticks = (int(left_ticks), int(right_ticks))
            self.v = 0.0
            self.w = 0.0
            return self.x, self.y, self.theta, 0.0, 0.0, 0.0, 0.0

        dl_ticks = int(left_ticks) - self.prev_ticks[0]
        dr_ticks = int(right_ticks) - self.prev_ticks[1]
        self.prev_ticks = (int(left_ticks), int(right_ticks))
        dt = max(1e-4, float(dt))
        lim = 2.0 * MAX_TICKS_PER_S * max(dt, 0.04) + 50
        bad_l, bad_r = abs(dl_ticks) > lim, abs(dr_ticks) > lim
        if bad_l and bad_r:
            return self.x, self.y, self.theta, self.v, self.w, 0.0, 0.0
        if bad_l:
            dl_ticks = dr_ticks
        elif bad_r:
            dr_ticks = dl_ticks
        if min(dl_ticks, dr_ticks) < -MAX_BACK_TICKS:
            self.v = self.w = 0.0
            return self.x, self.y, self.theta, 0.0, 0.0, 0.0, 0.0

        d_left = dl_ticks * self.m_per_tick
        d_right = dr_ticks * self.m_per_tick
        ds = 0.5 * (d_left + d_right)

        if abs(dl_ticks) <= self.stationary_tick_eps and abs(dr_ticks) <= self.stationary_tick_eps:
            self.no_tick_t += dt
        else:
            self.no_tick_t = 0.0
        if self.no_tick_t >= self.still_time:
            self.v = 0.0
            self.w = 0.0
            self.hist = []
            return self.x, self.y, self.theta, 0.0, 0.0, 0.0, 0.0

        if imu_valid:
            w = float(imu_yaw_rate)
            dtheta = w * dt
        elif self.wheel_track is not None and self.wheel_track > 0:
            dtheta = (d_right - d_left) / self.wheel_track
            w = dtheta / dt
        else:
            dtheta = 0.0
            w = 0.0

        mid_theta = self.theta + 0.5 * dtheta
        self.x += ds * math.cos(mid_theta)
        self.y += ds * math.sin(mid_theta)
        self.theta = wrap_angle(self.theta + dtheta)

        self.hist.append((dt, ds))
        while len(self.hist) > 1 and sum(h[0] for h in self.hist[1:]) >= self.speed_window:
            self.hist.pop(0)
        self.v = sum(h[1] for h in self.hist) / max(1e-4, sum(h[0] for h in self.hist))
        self.w = w
        return self.x, self.y, self.theta, self.v, self.w, ds, dtheta
