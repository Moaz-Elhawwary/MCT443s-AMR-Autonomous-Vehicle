import math, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from amr_control import settings as S
from amr_control.drive_logic import DriveLogic
S.OBSTACLE_MUST_APPROACH = False

dt = 1 / 30


class Car:
    def __init__(self):
        self.x = self.y = self.h = 0.0

    def step(self, steer):
        self.h += 0.5 * math.tan(steer) / S.WHEELBASE_M * dt
        self.x += 0.5 * math.cos(self.h) * dt
        self.y += 0.5 * math.sin(self.h) * dt

    @property
    def pose(self):
        return (self.x, self.y, self.h)

    @property
    def idx(self):
        return 1 if self.y > 0.2 else 0

    @property
    def offset(self):
        return [0.0, 0.4][self.idx] - self.y


L = DriveLogic(0.0)
car = Car()
t, log, steer = 0.0, [], 0.0
for i in range(int(16 / dt)):
    t += dt
    rng = math.inf
    if 4.0 < t < 4.6: rng = 0.9
    if 4.6 <= t < 5.2: rng = 0.5
    if 11.0 < t < 11.6: rng = 0.5
    steer, thr, st = L.update(t, True, car.offset, rng, dt, lane_index=car.idx, pose=car.pose)
    car.step(steer)
    if not log or log[-1][1] != st:
        log.append((round(t, 2), st, L.direction, round(thr, 2)))
for row in log: print(row)
assert L.switch_count == 2 and [r[2] for r in log if r[1] == "CHANGING"] == ["left", "right"]
print("ok")


L = DriveLogic(0.0)
car = Car()
t, ended = 0.0, None
for i in range(int(12 / dt)):
    t += dt
    rng = 0.5 if 3.0 < t < 3.5 else math.inf
    steer, _, _ = L.update(t, True, car.offset, rng, dt, lane_index=car.idx, pose=car.pose)
    car.step(steer)
    if car.idx == 1 and L.state == "FOLLOW" and ended is None:
        ended = t - L.change_t0
assert ended is not None and L.lane == 1 and "camera+odom" in L.last_arrival, (ended, L.last_arrival)
print("ok (lane change confirmed by camera+odom after %.2f s)" % ended)


from amr_control import drive_logic as DLM
L = DLM.DriveLogic(0.0)
d = lambda off, hd, v: math.degrees(L.stanley(off, hd, v))
assert abs(d(0.0, 0.0, 0.5)) < 1e-9
assert d(0.10, 0.0, 0.5) > 0 and d(-0.10, 0.0, 0.5) < 0
h = 0.10
assert d((S.LANE_LOOKAHEAD_M - S.WHEELBASE_M) * math.tan(h), h, 0.5) > 0
assert d(0.10, 0.0, 1.0) < d(0.10, 0.0, 0.2)
print("ok (stanley: 0.10 m at 0.5 m/s -> %.1f deg, at 1.0 m/s -> %.1f deg; max speed %.2f m/s)"
      % (d(0.10, 0.0, 0.5), d(0.10, 0.0, 1.0), DLM.MAX_SPEED_MPS))


S.STOP_DISTANCE_M = 1.0
L = DLM.DriveLogic(0.0)
t, dist, states = 0.0, 0.0, []
for i in range(int(20 / dt)):
    t += dt
    steer, thr, st = L.update(t, True, 0.0, math.inf, dt, travelled=dist)
    dist += thr * 0.11 * dt * 10
    if not states or states[-1] != st:
        states.append(st)
assert states[-1] == "DONE" and thr == 0.0 and 1.0 <= dist < 1.1, (states, dist)
L2 = DLM.DriveLogic(0.0)
for i in range(int(5 / dt)):
    _, thr2, _ = L2.update(i * dt, True, 0.0, math.inf, dt, travelled=None)
assert thr2 == 0.0
S.STOP_DISTANCE_M = None
print("ok (stop distance: states %s, stopped at %.2f m; no odom -> no throttle)" % (" -> ".join(states), dist))


S.STOP_DISTANCE_M = 1.0
L = DLM.DriveLogic(0.0)
t, dist = 0.0, 0.0
for i in range(int(4 / dt)):
    t += dt
    _, thr, st = L.update(t, True, 0.0, 0.8, dt, travelled=dist)
moving = thr
_, thr, st = L.update(t + dt, True, 0.0, 0.20, dt, travelled=dist)
assert moving > 0 and thr == 0.0 and st == "OBSTACLE_STOP", (moving, thr, st)
_, thr, st = L.update(t + 2 * dt, True, 0.0, math.inf, dt, travelled=dist)
assert thr == 0.0 and st == "OBSTACLE_STOP"
S.STOP_DISTANCE_M = None
print("ok (obstacle stop: throttle %.2f -> 0.00 in one tick at 0.20 m, stays OBSTACLE_STOP)" % moving)


L = DriveLogic(0.0)
t = 0.0
for i in range(int(4 / dt)):
    t += dt
    L.update(t, True, 0.0, math.inf, dt)
assert L.state == "FOLLOW" and L.throttle > 0
_, thr, st = L.update(t + dt, True, 0.0, None, dt)
assert st == "SENSOR_FAULT" and thr == 0.0
_, thr, st = L.update(t + 2 * dt, True, 0.0, math.inf, dt)
assert st == "FOLLOW", st
print("sensor fault ok")

S.LANE_CHANGES_ENABLED = False
L = DriveLogic(0.0)
t = 0.0
for i in range(int(4 / dt)):
    t += dt
    L.update(t, True, 0.0, math.inf, dt)
for i in range(S.OBSTACLE_CONFIRM_READINGS):
    t += dt
    _, thr, st = L.update(t, True, 0.0, S.SWITCH_RANGE - 0.1, dt)
assert st == "OBSTACLE_STOP" and thr == 0.0 and L.switch_count == 0
_, thr, st = L.update(t + dt, True, 0.0, math.inf, dt)
assert st == "OBSTACLE_STOP"
S.LANE_CHANGES_ENABLED = True
print("task1 obstacle stop ok")


S.WAIT_FOR_GO = True
_sd, S.START_DELAY = S.START_DELAY, 2.0
L = DriveLogic(0.0)
for k in range(1, 300):
    _, thr, st = L.update(k * dt, True, 0.0, math.inf, dt)
assert st == "WAITING" and thr == 0.0
L.start(10.0)
_, _, st = L.update(11.0, True, 0.0, math.inf, dt)
assert st == "WAITING"
_, _, st = L.update(12.1, True, 0.0, math.inf, dt)
assert st == "FOLLOW", st
S.WAIT_FOR_GO, S.START_DELAY = False, _sd
print("wait for go ok")

for idx, want in ((1, "right"), (0, "left")):
    L = DriveLogic(0.0)
    t = 0.0
    for i in range(int(3 / dt)):
        t += dt
        L.update(t, True, 0.0, math.inf, dt, lane_index=idx, pose=(0.0, 0.0, 0.0))
    for i in range(S.OBSTACLE_CONFIRM_READINGS):
        t += dt
        L.update(t, True, 0.0, S.SWITCH_RANGE - 0.1, dt, lane_index=idx, pose=(0.0, 0.0, 0.0))
    assert L.state == "CHANGING" and L.direction == want, (idx, L.direction)
print("lane-index direction ok")


def test_sensor_fault_before_go_stays_waiting(monkeypatch):
    monkeypatch.setattr(S, "WAIT_FOR_GO", True)
    d = DriveLogic(0.0)
    d.update(5.0, True, 0.0, None, 0.05)
    assert d.state == "SENSOR_FAULT"
    _, thr, st = d.update(6.0, True, 0.0, math.inf, 0.05)
    assert st == "WAITING" and thr == 0.0


def test_odometry_ignores_counter_reset():
    from amr_control.odometry_logic import OdometryLogic
    o = OdometryLogic(wheel_diameter=0.065, ticks_per_rev=1494, wheel_track=0.22, stationary_tick_eps=0)
    o.update(50000, 50000, 0.0, 0.02)
    o.update(50100, 50100, 0.0, 0.02)
    x = o.x
    o.update(0, 0, 0.0, 0.02)
    assert o.x == x
    o.update(100, 100, 0.0, 0.02)
    assert o.x > x


def test_finish_coast():
    S.STOP_DISTANCE_M = 10.0
    L = DriveLogic(0.0)
    t, dist, st = 0.0, 0.0, None
    for i in range(int(60 / dt)):
        t += dt
        valid = dist < 9.5
        steer, thr, st = L.update(t, valid, 0.0, math.inf, dt, travelled=dist)
        dist += thr * 0.5 * dt
        if st == "DONE":
            break
    S.STOP_DISTANCE_M = None
    assert st == "DONE" and dist >= 10.0, (st, dist)
    S.STOP_DISTANCE_M = 10.0
    L = DriveLogic(0.0)
    t, dist = 0.0, 0.0
    for i in range(int(20 / dt)):
        t += dt
        steer, thr, st = L.update(t, dist < 2.0, 0.0, math.inf, dt, travelled=dist)
        dist += thr * 0.5 * dt
    S.STOP_DISTANCE_M = None
    assert st == "LANE_LOST" and thr == 0.0, st


def test_backlash_compensation():
    from amr_control.robot_driver import backlash_target
    import amr_control.settings as SS
    old = SS.SERVO_BACKLASH_DEG
    SS.SERVO_BACKLASH_DEG = 3.0
    try:
        cmd, ref, d = backlash_target(85.0, 83.5, 1)
        assert (round(cmd, 2), d) == (86.5, 1)
        cmd, ref, d = backlash_target(84.9, ref, d)
        assert d == 1 and round(cmd, 2) == 86.4
        cmd, ref, d = backlash_target(83.5, ref, d)
        assert (round(cmd, 2), d) == (82.0, -1)
        cmd, ref, d = backlash_target(83.7, ref, d)
        assert d == -1
    finally:
        SS.SERVO_BACKLASH_DEG = old


def test_odometry_keeps_yaw_through_empty_steps():
    from amr_control.odometry_logic import OdometryLogic
    o = OdometryLogic(0.0845, 1494, still_time=0.2)
    o.update(0, 0, 0.0, 0.02)
    ticks, yaw = 0, 0.0
    for k in range(100):
        if k % 5 != 4:
            ticks += 10
        o.update(ticks, ticks, 0.5, 0.02)
    assert abs(o.theta - 1.0) < 0.02, o.theta
    assert abs(o.v - 0.071) < 0.01, o.v
    for k in range(20):
        o.update(ticks, ticks, 0.5, 0.02)
    th = o.theta
    for k in range(20):
        o.update(ticks, ticks, 0.5, 0.02)
    assert o.theta == th and o.v == 0.0


def test_odom_curve_lane_change():
    try:
        L = DriveLogic(0.0)
        t, x, y, h, v = 0.0, 0.0, 0.0, 0.0, 0.5
        for i in range(int(3 / dt)):
            t += dt
            L.update(t, True, 0.0, math.inf, dt, lane_index=0, pose=(x, y, h))
        for i in range(S.OBSTACLE_CONFIRM_READINGS):
            t += dt
            L.update(t, True, 0.0, S.SWITCH_RANGE - 0.1, dt, lane_index=0, pose=(x, y, h))
        assert L.state == "CHANGING" and L.direction == "left"
        ymax, idx = 0.0, 0
        for k in range(int(6 / dt)):
            t += dt
            if y > 0.2:
                idx = 1
            steer, _, st = L.update(t, True, -0.4 if idx == 0 else 0.0, math.inf, dt,
                                    lane_index=idx, pose=(x, y, h), speed=v, yaw_rate=v * math.tan(0.0))
            if st != "CHANGING":
                break
            x += v * math.cos(h) * dt
            y += v * math.sin(h) * dt
            h += v / S.WHEELBASE_M * math.tan(steer) * dt
            ymax = max(ymax, y)
        assert st == "FOLLOW" and L.lane == 1, (st, L.last_arrival)
        assert L.last_arrival.startswith("odom curve, camera+odom"), L.last_arrival
        assert abs(y - 0.40) < 0.03 and abs(math.degrees(h)) < 3 and ymax < 0.43, (y, math.degrees(h), ymax)
    finally:
        pass


def test_obstacle_counts_readings_not_ticks():
    old = S.LANE_CHANGES_ENABLED
    S.LANE_CHANGES_ENABLED = False
    try:
        L = DriveLogic(0.0)
        t = 0.0
        for i in range(int(3 / dt)):
            t += dt
            L.update(t, True, 0.0, math.inf, dt, lane_index=0, range_seq=i)
        seq = 10_000
        for n in range(S.OBSTACLE_CONFIRM_READINGS - 1):
            seq += 1
            for _ in range(3):
                t += dt
                L.update(t, True, 0.0, 0.6, dt, lane_index=0, range_seq=seq)
        assert L.state == "FOLLOW", L.state
        seq += 1
        t += dt
        L.update(t, True, 0.0, 0.6, dt, lane_index=0, range_seq=seq)
        assert L.state == "OBSTACLE_STOP", L.state
    finally:
        S.LANE_CHANGES_ENABLED = old


def test_obstacle_must_approach():
    old = S.LANE_CHANGES_ENABLED, S.OBSTACLE_MUST_APPROACH
    S.LANE_CHANGES_ENABLED, S.OBSTACLE_MUST_APPROACH = False, True
    try:
        L = DriveLogic(0.0)
        t, seq = 0.0, 0
        for i in range(int(3 / dt)):
            t += dt; seq += 1
            L.update(t, True, 0.0, math.inf, dt, lane_index=0, range_seq=seq)
        for r in [0.62, 0.61, 0.62, 0.62, 0.61, 0.62, 0.63, 0.62, 0.61, 0.62] * 3:
            t += dt; seq += 1
            L.update(t, True, 0.0, r, dt, lane_index=0, range_seq=seq)
        assert L.state == "FOLLOW", L.state
        for r in [2.16, 0.76, 0.76, 0.69, 1.88, 1.88, 1.75, 1.69, 1.65, 0.76, 0.73, 0.70,
                  0.66, 0.63, 0.60, 0.58, math.inf]:
            t += dt; seq += 1
            L.update(t, True, 0.0, r, dt, lane_index=0, range_seq=seq)
        assert L.state == "FOLLOW", L.state
        r = 1.55
        for n in range(S.OBSTACLE_CONFIRM_READINGS):
            t += dt; seq += 1
            L.update(t, True, 0.0, r, dt, lane_index=0, range_seq=seq)
            r -= 0.05
            if n == 2:
                t += dt; seq += 1
                L.update(t, True, 0.0, 0.62, dt, lane_index=0, range_seq=seq)
        assert L.state == "OBSTACLE_STOP", L.state
    finally:
        S.LANE_CHANGES_ENABLED, S.OBSTACLE_MUST_APPROACH = old
