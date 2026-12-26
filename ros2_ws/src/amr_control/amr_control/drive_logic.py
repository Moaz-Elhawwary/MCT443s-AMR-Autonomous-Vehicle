import math

from amr_control import settings as S

FOLLOW, CHANGING, WAITING, LANE_LOST, DONE = "FOLLOW", "CHANGING", "WAITING", "LANE_LOST", "DONE"
OBSTACLE_STOP = "OBSTACLE_STOP"
SENSOR_FAULT = "SENSOR_FAULT"
FINISHING = "FINISHING"

MAX_SPEED_MPS = (S.HIWONDER_MAX_SPEED * 100.0 / S.ENCODER_TICKS_PER_REV) * math.pi * S.WHEEL_DIAMETER


class DriveLogic:
    def __init__(self, t_start: float):
        self.t_start = t_start
        self.state = WAITING
        self.throttle = 0.0
        self.target = 0.0
        self.target_final = 0.0
        self.change_t0 = 0.0
        self.last_switch_t = -1e9
        self.switch_count = 0
        self.obstacle_hits = 0
        self.last_rng = None
        self.range_seq = None
        self.prev_offset = None
        self.last_lane_t = t_start
        self.direction = ""
        self.index_at_start = None
        self.go = not S.WAIT_FOR_GO
        self.lane_index = None
        self.lane = None
        self.pose0 = None
        self.trim = S.STEERING_TRIM_DEG
        self.trim_block_t = -1e9
        self.trim_acc = 0.0
        self.cmd_hist = []
        self.progress = 0.0
        self.rejected = 0
        self.last_arrival = ""
        self.pose_hist = []
        self.cam_age = None
        self.line_mem = None
        self.line_hist = []
        self.change_line = None
        self.last_trav = None
        self.finish_mem = False
        self.cam_crossed = False
        self.curve_end_t = None

    def stanley(self, offset, heading, speed):
        e_front = offset - (S.LANE_LOOKAHEAD_M - S.WHEELBASE_M) * math.tan(heading)
        v = speed if speed is not None else self.throttle * MAX_SPEED_MPS
        v = max(0.0, v)
        return (S.STANLEY_HEADING_GAIN * heading
                + math.atan2(S.STANLEY_K * e_front, v + S.STANLEY_SOFT_SPEED))

    def start(self, now):
        if not self.go:
            self.go = True
            self.t_start = now
            self.last_lane_t = now

    @staticmethod
    def _approach(hits, last, rng, limit):
        if rng >= limit:
            return 0, rng
        if not S.OBSTACLE_MUST_APPROACH:
            return hits + 1, rng
        if hits > 0 and last - rng > S.OBSTACLE_MAX_STEP_M:
            return hits, last
        if hits > 0 and rng < last:
            return hits + 1, rng
        return (1 if rng >= S.OBSTACLE_START_MIN_M else 0), rng

    def _next_direction(self) -> str:
        lane = self.lane if self.lane is not None else self.lane_index
        return "right" if lane == 1 else "left"

    def _progress(self, pose, sign):
        if pose is None or self.pose0 is None:
            return None
        x0, y0, h0 = self.pose0
        x, y, h = pose
        lat = -(x - x0) * math.sin(h0) + (y - y0) * math.cos(h0)
        lat += S.LANE_LOOKAHEAD_M * math.sin(h - h0)
        return sign * lat

    def _curve_steer(self, pose, sign, speed):
        x0, y0, h0 = self.pose0
        x, y, h = pose
        s = (x - x0) * math.cos(h0) + (y - y0) * math.sin(h0)
        lat = -(x - x0) * math.sin(h0) + (y - y0) * math.cos(h0)
        L, D = S.LANE_CHANGE_LENGTH_M, sign * S.LANE_CHANGE_OFFSET
        u = min(1.0, max(0.0, s / L))
        y_ref = D * (1 - math.cos(math.pi * u)) / 2
        slope = D * math.pi / (2 * L) * math.sin(math.pi * u) if s < L else 0.0
        kappa = D * math.pi ** 2 / (2 * L * L) * math.cos(math.pi * u) if s < L else 0.0
        psi_ref = math.atan(slope)
        kappa *= math.cos(psi_ref) ** 3
        e_head = math.atan2(math.sin(psi_ref - (h - h0)), math.cos(psi_ref - (h - h0)))
        v = max(0.0, speed if speed is not None else self.throttle * MAX_SPEED_MPS)
        e_y = (y_ref - lat) * math.cos(h - h0) - S.WHEELBASE_M * math.sin(h - h0 - psi_ref)
        steer = (math.atan(S.WHEELBASE_M * kappa) + e_head
                 + math.atan2(S.STANLEY_K * e_y, v + S.STANLEY_SOFT_SPEED))
        return steer, s >= L + S.LANE_CHANGE_SETTLE_M

    def _auto_trim(self, now, dt, cmd_deg, following, speed, yaw_rate):
        self.cmd_hist.append((now, cmd_deg))
        while len(self.cmd_hist) > 1 and self.cmd_hist[1][0] <= now - S.AUTO_TRIM_DELAY_S:
            self.cmd_hist.pop(0)
        if self.state != FOLLOW or not following:
            self.trim_block_t = now
        if self.last_trav is None or self.last_trav < S.AUTO_TRIM_START_M:
            return
        if not (following and self.state == FOLLOW and speed is not None and speed > 0.5
                and now - self.trim_block_t >= S.AUTO_TRIM_HOLDOFF_S
                and yaw_rate is not None and abs(math.degrees(yaw_rate)) < S.AUTO_TRIM_MAX_RATE_DPS
                and abs(cmd_deg - self.trim) < 8.0
                and now - self.cmd_hist[0][0] >= S.AUTO_TRIM_DELAY_S - 0.03):
            return
        eff = math.degrees(math.atan(S.WHEELBASE_M * yaw_rate / speed))
        zero = self.cmd_hist[0][1] - eff / S.AUTO_TRIM_GAIN
        self.trim_acc += dt
        a = dt / max(dt, min(S.AUTO_TRIM_TAU_S, self.trim_acc))
        self.trim += a * (zero - self.trim)
        self.trim = max(-S.AUTO_TRIM_MAX_DEG, min(S.AUTO_TRIM_MAX_DEG, self.trim))

    def _arrive(self, sign, why):
        if self.lane is not None:
            n = max(1, len(S.LANE_CENTRES_Y))
            self.lane = int(min(n - 1, max(0, self.lane + (1 if sign > 0 else -1))))
        self.last_arrival = why
        self.state = FOLLOW
        self.target = 0.0
        if self.pose0 is not None:
            self.change_line = (self.pose0[0], self.pose0[1] + sign * S.LANE_CHANGE_OFFSET, self.pose0[2])

    def _remember_line(self, now, travelled, pose, offset, heading):
        x, y, th = pose
        L = S.LANE_LOOKAHEAD_M
        line = (x + math.cos(th) * L - math.sin(th) * offset,
                y + math.sin(th) * L + math.cos(th) * offset, th + heading)
        self.line_hist.append((now, travelled, line))
        while len(self.line_hist) > 1 and self.line_hist[0][0] < now - 3.0:
            self.line_hist.pop(0)

    def _pick_line(self, now, travelled):
        if travelled is None:
            return False
        ok = [h for h in self.line_hist
              if travelled - S.FINISH_MEMORY_WINDOW_M <= h[1] <= travelled - S.FINISH_MEMORY_BACK_M
              and now - h[0] < 3.0]
        if len(ok) >= S.FINISH_MEMORY_MIN_SAMPLES:
            xref = ok[-1][2][0]
            phis = sorted(h[2][2] for h in ok)
            ys = sorted(h[2][1] + math.tan(h[2][2]) * (xref - h[2][0]) for h in ok)
            self.line_mem = (xref, ys[len(ys) // 2], phis[len(phis) // 2])
            return True
        if self.change_line is not None:
            self.line_mem = self.change_line
            return True
        return False

    def _memory_steer(self, pose, speed, yaw_rate):
        px, py, phi = self.line_mem
        x, y, th = pose
        L = S.LANE_LOOKAHEAD_M
        dx, dy = px - x, py - y
        nx = math.cos(th) * dx + math.sin(th) * dy
        ny = -math.sin(th) * dx + math.cos(th) * dy
        h = math.atan2(math.sin(phi - th), math.cos(phi - th))
        off = ny + (L - nx) * math.tan(h)
        steer_deg = math.degrees(self.stanley(off, h, speed))
        if S.PREDICT_YAW_DAMP > 0 and yaw_rate is not None:
            steer_deg -= math.degrees(S.PREDICT_YAW_DAMP * yaw_rate)
        steer_deg += self.trim
        steer_deg = max(-S.STEERING_MAX_DEG, min(S.STEERING_MAX_DEG, steer_deg))
        if S.STEERING_INVERT:
            steer_deg = -steer_deg
        return math.radians(steer_deg)

    def _finish_from_memory(self, dt, pose, speed, yaw_rate):
        steer = self._memory_steer(pose, speed, yaw_rate)
        want = min(S.FINISH_SPEED, max(self.throttle, S.FINISH_MIN_THROTTLE))
        step = S.THROTTLE_RAMP_PER_S * dt
        self.throttle += max(-step, min(step, want - self.throttle))
        return steer, self.throttle, self.state

    def _stop_steer(self, now, pose, speed, yaw_rate):
        if not S.STOP_HOLD_STEER or speed is None or speed < S.STOP_STEER_MIN_SPEED:
            return 0.0
        if self.line_mem is None and not self._pick_line(now, self.last_trav):
            if self.line_hist and now - self.line_hist[-1][0] < 2.0:
                self.line_mem = self.line_hist[-1][2]
        if self.line_mem is not None and pose is not None:
            return self._memory_steer(pose, speed, yaw_rate)
        trim = -self.trim if S.STEERING_INVERT else self.trim
        return math.radians(trim)

    def _predicting(self, pose):
        return (S.STEER_SOURCE == "predict" and S.CAM_DELAY_S > 0
                and pose is not None and len(self.pose_hist) > 1)

    def _steer_inputs(self, now, offset, heading, pose, cam_stamp=None):
        L = S.LANE_LOOKAHEAD_M
        if S.STEER_SOURCE == "predict" and pose is not None and len(self.pose_hist) > 1:
            age = now - cam_stamp if cam_stamp is not None else None
            if not (S.CAM_STAMP_DYNAMIC and age is not None and 0.0 <= age <= S.CAM_STAMP_MAX_AGE_S):
                age = None
            self.cam_age = age
            t_cam = now - (age if age is not None else S.CAM_DELAY_S)
            past = self.pose_hist[0]
            for h in self.pose_hist:
                if h[0] > t_cam:
                    break
                past = h
            xa, ya, ta = past[1]
            xb, yb, tb = pose
            ca, sa = math.cos(ta), math.sin(ta)
            px, py = xa + ca * L - sa * offset, ya + sa * L + ca * offset
            cb, sb = math.cos(tb), math.sin(tb)
            nx, ny = cb * (px - xb) + sb * (py - yb), -sb * (px - xb) + cb * (py - yb)
            h_now = heading + (ta - tb)
            h_now = math.atan2(math.sin(h_now), math.cos(h_now))
            return ny + (L - nx) * math.tan(h_now), h_now
        return offset, heading

    def update(self, now, lane_valid, offset, rng, dt, lane_index=None, heading=0.0, speed=None,
               travelled=None, pose=None, yaw_rate=None, range_seq=None, cam_stamp=None):
        if travelled is not None:
            self.last_trav = travelled
        if rng is None:
            if self.state not in (OBSTACLE_STOP, DONE):
                self.state = SENSOR_FAULT
            self.throttle = 0.0
            return self._stop_steer(now, pose, speed, yaw_rate), 0.0, self.state
        if self.state == SENSOR_FAULT:
            self.state = FOLLOW if self.go and now - self.t_start >= S.START_DELAY else WAITING
        if self.state == OBSTACLE_STOP:
            self.throttle = 0.0
            return self._stop_steer(now, pose, speed, yaw_rate), 0.0, self.state
        if S.STOP_RANGE is not None and rng < S.STOP_RANGE:
            self.state = OBSTACLE_STOP
            self.throttle = 0.0
            return self._stop_steer(now, pose, speed, yaw_rate), 0.0, self.state

        if self.state == DONE:
            self.throttle = 0.0
            return self._stop_steer(now, pose, speed, yaw_rate), 0.0, self.state
        if (S.STOP_DISTANCE_M is not None and travelled is not None
                and travelled >= S.STOP_DISTANCE_M):
            self.state = DONE
            self.throttle = 0.0
            return self._stop_steer(now, pose, speed, yaw_rate), 0.0, self.state
        if S.STOP_DISTANCE_M is not None and travelled is None:
            self.throttle = 0.0
            return self._stop_steer(now, pose, speed, yaw_rate), 0.0, self.state

        if pose is not None:
            self.pose_hist.append((now, pose))
            while len(self.pose_hist) > 2 and self.pose_hist[1][0] <= now - 1.0:
                self.pose_hist.pop(0)
        self.lane_index = lane_index
        if self.lane is None and lane_index is not None:
            self.lane = int(lane_index)

        if self.state == WAITING:
            if not self.go:
                self.throttle = 0.0
                return self._stop_steer(now, pose, speed, yaw_rate), 0.0, self.state
            if now - self.t_start >= S.START_DELAY:
                self.state = FOLLOW
            else:
                return self._stop_steer(now, pose, speed, yaw_rate), 0.0, self.state

        if range_seq is None or range_seq != self.range_seq:
            self.range_seq = range_seq
            self.obstacle_hits, self.last_rng = self._approach(
                self.obstacle_hits, self.last_rng, rng, S.SWITCH_RANGE)

        if not S.LANE_CHANGES_ENABLED and self.obstacle_hits >= S.OBSTACLE_CONFIRM_READINGS:
            self.state = OBSTACLE_STOP
            self.throttle = 0.0
            return self._stop_steer(now, pose, speed, yaw_rate), 0.0, self.state

        change_due = (S.LANE_CHANGES_ENABLED and self.obstacle_hits >= S.OBSTACLE_CONFIRM_READINGS
                      and now - self.last_switch_t >= S.SWITCH_COOLDOWN)
        if change_due and self.state == FINISHING:
            self.state = FOLLOW
            self.finish_mem = False

        if (S.FINISH_LINE_MEMORY and S.STOP_DISTANCE_M is not None and travelled is not None
                and pose is not None and self.state in (FOLLOW, FINISHING)
                and travelled >= S.STOP_DISTANCE_M - S.FINISH_COAST_M
                and not change_due
                and (self.finish_mem or self._pick_line(now, travelled))):
            self.state = FINISHING
            self.finish_mem = True
            return self._finish_from_memory(dt, pose, speed, yaw_rate)

        if lane_valid:
            self.last_lane_t = now
        elif now - self.last_lane_t > S.LANE_LOST_TIMEOUT:
            self.state = LANE_LOST
        if (self.state in (LANE_LOST, FOLLOW, CHANGING, FINISHING) and not lane_valid
                and now - self.last_lane_t > S.LANE_LOST_TIMEOUT
                and S.STOP_DISTANCE_M is not None and travelled is not None
                and travelled >= S.STOP_DISTANCE_M - S.FINISH_COAST_M):
            self.state = FINISHING
            want = min(S.FINISH_SPEED, max(self.throttle, S.FINISH_MIN_THROTTLE))
            step = S.THROTTLE_RAMP_PER_S * dt
            self.throttle += max(-step, min(step, want - self.throttle))
            return math.radians(self.trim), self.throttle, self.state
        if self.state == LANE_LOST:
            if lane_valid:
                self.state = FOLLOW
                self.target = 0.0
            else:
                self.throttle = 0.0
                return self._stop_steer(now, pose, speed, yaw_rate), 0.0, self.state
        if self.state == FINISHING:
            self.state = FOLLOW

        if (self.state == FOLLOW and self.obstacle_hits >= S.OBSTACLE_CONFIRM_READINGS
                and pose is not None and now - self.last_switch_t >= S.SWITCH_COOLDOWN):
            self.direction = self._next_direction()
            sign = -1.0 if self.direction == "left" else 1.0
            self.target_final = sign * S.LANE_CHANGE_OFFSET
            self.change_t0 = now
            self.index_at_start = lane_index
            self.pose0 = (pose[0], pose[1], 0.0)
            self.last_switch_t = now
            self.switch_count += 1
            self.state = CHANGING
            self.line_hist = []
            self.change_line = None
            self.cam_crossed = False
            self.curve_end_t = None

        curve_steer = None
        if self.state == CHANGING and pose is not None:
            sign = 1.0 if self.direction == "left" else -1.0
            curve_steer, done = self._curve_steer(pose, sign, speed)
            self.target = self.target_final
            jumped = (lane_valid and self.prev_offset is not None
                      and abs(offset - self.prev_offset) > S.LANE_CROSS_JUMP)
            new_lane = (lane_index is not None and self.index_at_start is not None
                        and lane_index != self.index_at_start)
            prog = self._progress(pose, sign)
            self.progress = prog
            if (jumped or new_lane) and prog >= S.CROSS_CONFIRM_M:
                self.cam_crossed = True
            elif jumped or new_lane:
                self.rejected += 1
                if new_lane:
                    self.index_at_start = lane_index
            if done:
                curve_steer = None
                if self.curve_end_t is None:
                    self.curve_end_t = now
                if self.cam_crossed:
                    self._arrive(sign, f"odom curve, camera+odom ({prog:.2f} m)")
                elif prog is not None and prog >= S.ODOM_CROSSED_M:
                    self._arrive(sign, f"odom curve, odom ({prog:.2f} m)")
                elif now - self.curve_end_t > S.LANE_CHANGE_TIMEOUT:
                    if prog >= S.ODOM_CROSSED_M:
                        self._arrive(sign, f"odom curve, odom only ({prog:.2f} m, camera missed it)")
                    else:
                        self.last_arrival = "timeout, lane unchanged"
                        self.state = FOLLOW
                        self.target = 0.0
        elif self.state == CHANGING:
            pass
        else:
            self.target = 0.0

        if lane_valid:
            self.prev_offset = offset

        if curve_steer is not None:
            steer_deg = math.degrees(curve_steer)
        elif not lane_valid:
            steer_deg = 0.0
        else:
            offset, heading = self._steer_inputs(now, offset, heading, pose, cam_stamp)
            if pose is not None and self.state == FOLLOW and travelled is not None:
                self._remember_line(now, travelled, pose, offset, heading)
            steer_deg = math.degrees(self.stanley(offset - self.target, heading, speed))
            damp = S.PREDICT_YAW_DAMP if self._predicting(pose) else S.STANLEY_YAW_DAMP
            if damp > 0 and yaw_rate is not None:
                steer_deg -= math.degrees(damp * yaw_rate)
            if S.LAUNCH_STEER_MAX_DEG is not None and speed is not None:
                f = min(1.0, max(0.0, speed) / S.LAUNCH_STEER_FULL_MPS)
                cap = S.LAUNCH_STEER_MAX_DEG + (S.STEERING_MAX_DEG - S.LAUNCH_STEER_MAX_DEG) * f
                steer_deg = max(-cap, min(cap, steer_deg))
        steer_deg += self.trim
        steer_deg = max(-S.STEERING_MAX_DEG, min(S.STEERING_MAX_DEG, steer_deg))
        if S.AUTO_TRIM:
            self._auto_trim(now, dt, steer_deg, curve_steer is None and lane_valid, speed, yaw_rate)
        if S.STEERING_INVERT:
            steer_deg = -steer_deg

        want = S.LANE_CHANGE_SPEED if self.state == CHANGING else S.FULL_SPEED
        step = S.THROTTLE_RAMP_PER_S * dt
        self.throttle += max(-step, min(step, want - self.throttle))

        return math.radians(steer_deg), self.throttle, self.state
