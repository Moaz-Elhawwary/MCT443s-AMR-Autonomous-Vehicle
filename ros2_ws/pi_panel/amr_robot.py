"""Robot control for the web panel: E-STOP, sensor stack, drive runs, recordings, live data, settings.

Everything runs through `docker exec` into the amr_ros2 container, with timeouts, from the panel's
own threads. Live values come from the panel_bridge node in the container (127.0.0.1:8081).

Modes: "stopped" (no robot nodes) -> "sensors" (everything except the drive controller: camera,
lane detector, driver, encoders, IMU, odometry, ultrasonic, localization) -> "driving" (plus the
drive controller, with one-run setting overrides passed as AMR_SETTINGS, never written to files).
"""

import collections
import json
import os
import re
import shutil
import subprocess
import tarfile
import threading
import time
import urllib.error
import urllib.request

CONTAINER = "amr_ros2"
ROS_ENV = "source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash"
WS = os.environ.get("AMR_WS", "/home/pi/amr_ws")
BAGS = "/home/pi/bags"
BRIDGE = "http://127.0.0.1:8081"
SENSOR_NODES = ["encoders", "robot_driver", "imu", "odometry", "ultrasonic", "localization"]
NODE_PATTERN = "ros2 launch|ros2 run|lib/amr_control/|lib/amr_perception/|camera_node"
BAG_TOPICS = ("/lane/offset /lane/heading /lane/valid /lane/index /lane/stamp /cmd_drive /mission/state /mission/trim /mission/cam_age /mission/lane "
              "/odom /imu/data /wheel/ticks /ultrasonic/range /robot_pose "
              "/camera/image_raw/compressed /lane/debug_image/compressed")   # camera: tune detection on real runs
NAME_RE = re.compile(r"^[A-Za-z0-9_-]{1,40}$")

_lock = threading.Lock()
ROBOT = {"mode": "stopped", "busy": "", "run": None, "recording": None, "armed": None}
LOG = collections.deque(maxlen=60)
_abort = threading.Event()
_go = threading.Event()          # GO pressed for the armed task


def log(msg):
    LOG.append(f"{time.strftime('%H:%M:%S')}  {msg}")
    print("robot:", msg, flush=True)


def _run(args, timeout=8, env=None):
    try:
        r = subprocess.run(args, capture_output=True, text=True, timeout=timeout, env=env)
        return r.returncode, (r.stdout + r.stderr).strip()
    except Exception as exc:  # noqa: BLE001
        return -1, str(exc)


def dexec(cmd, timeout=8):
    return _run(["docker", "exec", CONTAINER, "bash", "-c", cmd], timeout)


def dexec_bg(cmd, logname, settings=""):
    args = ["docker", "exec", "-d"]
    if settings:
        args += ["-e", f"AMR_SETTINGS={settings}"]
    args += [CONTAINER, "bash", "-c", f"{ROS_ENV} && exec {cmd} > /tmp/{logname}.log 2>&1"]
    return _run(args, 10)


def container_running():
    rc, out = _run(["docker", "inspect", "-f", "{{.State.Running}}", CONTAINER], 5)
    return rc == 0 and out == "true"


def running(pattern):
    return _run(["docker", "exec", CONTAINER, "pgrep", "-f", pattern], 5)[0] == 0


# ---------- live data ----------
def bridge_get(path, timeout=0.6):
    try:
        with urllib.request.urlopen(BRIDGE + path, timeout=timeout) as r:
            return r.status, r.read(), r.headers.get("Content-Type", "")
    except Exception:  # noqa: BLE001
        return None, b"", ""


def bridge_post(path, timeout=1.0):
    try:
        req = urllib.request.Request(BRIDGE + path, data=b"", method="POST")
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.status, r.read(), ""
    except urllib.error.HTTPError as e:
        return e.code, e.read(), ""
    except Exception:  # noqa: BLE001
        return None, b"", ""


def sync_mode():
    """Keep ROBOT["mode"] true to what actually runs (nodes may be started or stopped from a
    terminal, or the panel restarted). One docker exec per call."""
    if ROBOT["busy"]:
        return
    if not container_running():
        ROBOT["mode"] = "stopped"
        return
    rc, out = _run(["docker", "exec", CONTAINER, "ps", "-eo", "cmd"], 5)
    if rc != 0:
        return
    if "lib/amr_control/drive_controller" in out:
        ROBOT["mode"] = "driving"
    elif any(f"lib/amr_control/{n}" in out for n in SENSOR_NODES) or "camera_node" in out:
        ROBOT["mode"] = "sensors"
    else:
        ROBOT["mode"] = "stopped"


def ensure_bridge():
    """Called from the panel's status loop: keep the bridge node alive while the container runs."""
    if ROBOT["busy"] or not container_running():
        return
    if bridge_get("/live", 0.4)[0] is None and not running("lib/amr_control/panel_bridge"):
        dexec_bg("ros2 run amr_control panel_bridge", "panel_bridge")


def live():
    code, body, _ = bridge_get("/live")
    if code != 200:
        return {"bridge": "not running"}
    try:
        return json.loads(body)
    except ValueError:
        return {"bridge": "bad data"}


# ---------- E-STOP (no key, never refused) ----------
def estop():
    """Cut the drive at once: stop the drive controller and zero both motors on the board,
    in parallel. robot_driver's watchdog then keeps them at zero and centres the servo."""
    _abort.set()
    t0 = time.monotonic()
    try:                                     # fastest path: bridge -> /estop -> robot_driver zeroes at once
        code, _, _ = bridge_post("/estop")
        fast = f"/estop {'sent' if code == 200 else 'NOT sent (' + str(code) + ')'} in {time.monotonic() - t0:.2f} s; "
    except Exception as exc:  # noqa: BLE001
        fast = f"/estop failed ({exc}); "

    def kill_controller():
        dexec("pkill -INT -f 'lib/amr_control/(drive_controller|teleop)'; sleep 0.5; "
              "pkill -KILL -f 'lib/amr_control/(drive_controller|teleop)'", 5)

    def zero_board():
        _run(["docker", "exec", CONTAINER, "python3", "-c",
              "import sys; sys.path.insert(0, '/ros2_ws/src/amr_control')\n"
              "from amr_control import i2c_bus as b\n"
              "d = b.I2CDevice(1, 0x34, retries=3)\n"
              "b.hiwonder_set_speed(d, [0, 0, 0, 0]); b.hiwonder_set_pwm(d, [0, 0, 0, 0])"], 5)

    th = [threading.Thread(target=f) for f in (zero_board, kill_controller)]
    for t in th:
        t.start()
    for t in th:
        t.join(6)
    with _lock:
        if ROBOT["mode"] == "driving":
            ROBOT["mode"] = "sensors"
    log(f"E-STOP: {fast}motors zeroed, drive controller stopped ({time.monotonic() - t0:.1f} s)")
    return f"E-STOP: {fast}motors zeroed, drive controller stopped ({time.monotonic() - t0:.1f} s)."


# ---------- stacks ----------
def _start_sensors(settings=""):
    if not running("perception.launch.py"):
        dexec_bg("ros2 launch amr_perception perception.launch.py", "perception")
    for n in SENSOR_NODES:
        if not running(f"lib/amr_control/{n}"):
            dexec_bg(f"ros2 run amr_control {n}", n, settings)   # robot_driver reads HIWONDER_ACCEL
    if not running("lib/amr_control/panel_bridge"):
        dexec_bg("ros2 run amr_control panel_bridge", "panel_bridge")


def start_sensors():
    if not container_running():
        return 503, "The ROS container is not running."
    with _lock:
        if ROBOT["busy"] or ROBOT["mode"] != "stopped":
            return 409, f"Already {ROBOT['busy'] or ROBOT['mode']}."
        ROBOT["busy"] = "starting sensors"

    def job():
        try:
            _start_sensors()
            time.sleep(10)
            with _lock:
                ROBOT["mode"] = "sensors"
            log("sensor stack running (no drive controller): camera, lane detector, driver, encoders, "
                "IMU, odometry, ultrasonic, localization")
        finally:
            ROBOT["busy"] = ""
    threading.Thread(target=job, daemon=True).start()
    return 200, "Starting the sensor stack (about 12 s). Nothing drives."


def _start_bag(name):
    dexec(f"rm -rf /tmp/bag_{name}", 5)
    dexec_bg(f"ros2 bag record -o /tmp/bag_{name} {BAG_TOPICS}", "bag")
    ROBOT["recording"] = name
    log(f"recording to {name}")


def _stop_bag():
    name = ROBOT["recording"]
    if not name:
        return
    dexec("pkill -INT -f 'ros2 bag record'", 5)
    time.sleep(3)
    os.makedirs(BAGS, exist_ok=True)
    dest = os.path.join(BAGS, name)
    k = 2
    while os.path.exists(dest):
        dest = os.path.join(BAGS, f"{name}-{k}")
        k += 1
    rc, out = _run(["docker", "cp", f"{CONTAINER}:/tmp/bag_{name}", dest], 60)
    dexec(f"rm -rf /tmp/bag_{name}", 10)
    ROBOT["recording"] = None
    log(f"recording saved: {os.path.basename(dest)}" if rc == 0 else f"recording NOT saved: {out[:120]}")


def _watch(run, timeout):
    """Follow /mission/state until the run ends; fills run["result"]. LANE_LOST counts only after
    the car has been in FOLLOW once (the camera takes a few seconds to start in a task launch)."""
    t0, lost_since, followed, stale_since = time.monotonic(), None, False, None
    while not _abort.is_set():
        lv = live()
        # the bridge keeps the last state forever: only a fresh one (< 1 s old) is from THIS run,
        # else the DONE of the previous run would end a new run at once
        fresh = (lv.get("age_s") or {}).get("state", 99) < 1.0
        st = lv.get("state") if fresh else None
        if st is None and followed:
            stale_since = stale_since or time.monotonic()
            if time.monotonic() - stale_since > 3:
                run["result"] = "stopped: drive controller silent (crashed or killed)"
                return
        else:
            stale_since = None
        if st in ("FOLLOW", "CHANGING"):
            followed = True
        if st in ("DONE", "OBSTACLE_STOP"):
            if st == "DONE":
                run["result"] = "finished (DONE)"
            elif run.get("task") == 1:
                run["result"] = "stopped for the obstacle (Task 1)"
            else:
                run["result"] = "SAFETY STOP: obstacle"
            return
        if st == "SENSOR_FAULT" and followed:
            lost_since = lost_since or time.monotonic()
            if time.monotonic() - lost_since > 4:
                run["result"] = "stopped: ultrasonic silent (SENSOR_FAULT)"
                return
        elif st == "LANE_LOST" and followed:
            lost_since = lost_since or time.monotonic()
            if time.monotonic() - lost_since > 4:
                run["result"] = "stopped: lane lost"
                return
        else:
            lost_since = None
        if time.monotonic() - t0 > timeout:
            run["result"] = f"stopped: {timeout:.0f} s time limit"
            return
        time.sleep(0.3)
    run["result"] = "stopped by E-STOP / Stop"


def start_task(task, speed, record, name, start_lane=0, tune=None):
    """Arm Task 1 / Task 2: the whole stack through amr_control/task<N>.launch.py (task settings,
    lane count, localization mode, WAIT_FOR_GO) plus panel_bridge. The car stands still until
    go_task() (GO button); the panel waits for the camera and the IMU bias first. Needs everything
    stopped first."""
    if not container_running():
        return 503, "The ROS container is not running."
    if task not in (1, 2):
        return 400, "Task must be 1 or 2."
    if not 0.0 < speed <= 1.0:
        return 400, "Speed must be between 0 and 1."
    if start_lane not in (0, 1) or (task == 1 and start_lane != 0):
        return 400, "Start lane must be 0 (right) or 1 (left, Task 2 only)."
    if record and not NAME_RE.match(name):
        return 400, "Recording name: letters, digits, - and _ only."
    with _lock:
        if ROBOT["busy"] or ROBOT["mode"] != "stopped":
            return 409, "Press Stop everything first (a task starts the whole stack itself)."
        ROBOT["busy"] = f"arming Task {task}"
    _abort.clear()
    _go.clear()
    # 20 Dec: was a hard-coded 0.4 cap, which overrode LANE_CHANGE_SPEED 0.6 in settings.py
    tune = tune or {}
    change = tune.get("LANE_CHANGE_SPEED", setting_float("LANE_CHANGE_SPEED", 0.4))
    ov = dict(tune, LANE_CHANGE_SPEED=min(speed, change), WAIT_FOR_GO=True)
    settings = ";".join(f"{k}={v!r}" for k, v in ov.items())
    run = {"speed": speed, "stop_m": 10.0, "lane_changes": task == 2, "task": task, "tune": tune_text(tune),
           "record": name if record else None, "started": time.strftime("%H:%M:%S"), "result": "arming"}
    ROBOT["run"] = run

    def job():
        try:
            if not running("lib/amr_control/panel_bridge"):
                dexec_bg("ros2 run amr_control panel_bridge", "panel_bridge")
            dexec_bg(f"ros2 launch amr_control task{task}.launch.py speed:={speed} start_lane:={start_lane}", f"task{task}", settings)
            with _lock:
                ROBOT["mode"] = "sensors"            # stack runs from here: a failed start needs Stop everything
            for _ in range(60):                      # stack up: a fresh /lane/valid seen by the bridge
                if _abort.is_set() or (live().get("age_s") or {}).get("lane_valid", 99) < 1.0:
                    break
                time.sleep(0.5)
            else:
                run["result"] = "not armed: camera never reported (30 s)"
                log(f"Task {task}: no camera after 30 s, not armed")
                return
            time.sleep(2)                            # IMU bias (1.5 s from launch) done, steady lane frames
            if _abort.is_set():
                run["result"] = "aborted before GO"
                return
            if record:
                _start_bag(name)                     # at ARM: `ros2 bag record` needs seconds to start on
                time.sleep(4)                        # the Pi; started at GO it missed most of a run (testrun8)
            ROBOT["armed"] = task
            ROBOT["busy"] = ""
            run["result"] = "ARMED: press GO"
            log(f"Task {task} ARMED: speed {speed}, start lane {start_lane}, {tune_text(tune)}. Press GO.")
            while not _go.is_set():                  # car stands (WAITING) until GO or Stop
                if _abort.is_set():
                    run["result"] = "disarmed (Stop)"
                    if ROBOT["recording"]:
                        _stop_bag()
                    return
                time.sleep(0.05)
            run["started"] = time.strftime("%H:%M:%S")
            with _lock:
                ROBOT["mode"] = "driving"
            log(f"Task {task} GO: stop at 10 m, lane changes {'on' if task == 2 else 'off'}")
            run["result"] = "driving"
            _watch(run, max(60.0, 10.0 / max(0.05, speed * 1.1) * 2 + 30))
            time.sleep(1.0)
            dexec("pkill -INT -f lib/amr_control/drive_controller", 5)
            log(f"Task {task} ended: {run['result']}")
            if ROBOT["recording"]:
                _stop_bag()
            with _lock:
                if ROBOT["mode"] == "driving":
                    ROBOT["mode"] = "sensors"
        except Exception as exc:  # noqa: BLE001
            run["result"] = f"error: {exc}"
            log(f"task error: {exc}")
        finally:
            ROBOT["armed"] = None
            ROBOT["busy"] = ""
    threading.Thread(target=job, daemon=True).start()
    return 200, (f"Arming Task {task} at speed {speed}: the stack starts (about 10 s), the car stands. "
                 "GO lights up when ready.")


def go_task():
    """GO for the armed task: /mission/go through panel_bridge (already running, so no ROS start-up
    delay); the drive controller leaves WAITING in its next tick."""
    if not ROBOT["armed"]:
        return 409, "Nothing armed: press Arm Task first."
    code, body, _ = bridge_post("/go")
    if code != 200:
        return 503, f"GO not sent: {body.decode(errors='replace') or 'panel_bridge not answering'}"
    _go.set()
    return 200, f"GO: Task {ROBOT['armed']} running."


def start_drive(speed, dist, lane_changes, record, name, tune=None):
    if not container_running():
        return 503, "The ROS container is not running."
    if not 0.0 < speed <= 1.0:
        return 400, "Speed must be between 0 and 1."
    if dist is not None and not 0.1 <= dist <= 50:
        return 400, "Stop distance must be 0.1 to 50 m, or empty."
    if record and not NAME_RE.match(name):
        return 400, "Recording name: letters, digits, - and _ only."
    with _lock:
        if ROBOT["busy"] or ROBOT["mode"] == "driving":
            return 409, f"Already {ROBOT['busy'] or ROBOT['mode']}."
        ROBOT["busy"] = "starting a drive"
    _abort.clear()
    tune = tune or {}
    ov = dict(tune, FULL_SPEED=speed, STOP_DISTANCE_M=dist,
              LANE_CHANGE_SPEED=min(speed, tune.get("LANE_CHANGE_SPEED", setting_float("LANE_CHANGE_SPEED", 0.4))))
    board_note = ""
    if ROBOT["mode"] != "stopped" and any(tune.get(k) != setting_float(k, None) for k in BOARD_KEYS if k in tune):
        board_note = " Motor board ramp NOT applied: sensors were already running (Stop everything first)."
    if not lane_changes:
        ov["SWITCH_RANGE"] = 0.0
    settings = ";".join(f"{k}={v!r}" for k, v in ov.items())
    run = {"speed": speed, "stop_m": dist, "lane_changes": lane_changes, "record": name if record else None,
           "tune": tune_text(tune),
           "started": time.strftime("%H:%M:%S"), "result": "starting"}
    ROBOT["run"] = run

    def job():
        try:
            if ROBOT["mode"] == "stopped":
                _start_sensors(";".join(f"{k}={tune[k]!r}" for k in BOARD_KEYS if k in tune))
                for _ in range(24):                  # sensors up: lane valid seen by the bridge
                    if _abort.is_set():
                        break
                    if live().get("lane_valid") is not None:
                        break
                    time.sleep(0.5)
                time.sleep(2)
            if _abort.is_set():
                run["result"] = "aborted before start"
                return
            if record:
                _start_bag(name)
                time.sleep(2)
            dexec_bg("ros2 run amr_control drive_controller", "drive_controller", settings)
            with _lock:
                ROBOT["mode"] = "driving"
            ROBOT["busy"] = ""
            log(f"driving: speed {speed}, stop after {dist if dist else 'never'} m, lane changes "
                f"{'on' if lane_changes else 'off'}")
            run["result"] = "driving"
            timeout = 600 if dist is None else max(30.0, dist / max(0.05, speed * 1.1) * 2 + 15)
            _watch(run, timeout)
            time.sleep(1.0)
            dexec("pkill -INT -f lib/amr_control/drive_controller", 5)
            log(f"drive ended: {run['result']}")
            if ROBOT["recording"]:
                _stop_bag()
            with _lock:
                if ROBOT["mode"] == "driving":
                    ROBOT["mode"] = "sensors"
        except Exception as exc:  # noqa: BLE001
            run["result"] = f"error: {exc}"
            log(f"drive error: {exc}")
        finally:
            ROBOT["busy"] = ""
    threading.Thread(target=job, daemon=True).start()
    return 200, (f"Starting: speed {speed}, stop after {dist if dist else 'no limit'} m. "
                 "The car moves as soon as the drive controller is up (about 2 s)." + board_note)


def start_teleop(speed, record, name):
    if not container_running():
        return 503, "The ROS container is not running."
    if not 0.0 < speed <= 1.0:
        return 400, "Speed must be between 0 and 1."
    if record and not NAME_RE.match(name):
        return 400, "Recording name: letters, digits, - and _ only."
    with _lock:
        if ROBOT["busy"] or ROBOT["mode"] == "driving":
            return 409, f"Already {ROBOT['busy'] or ROBOT['mode']}."
        ROBOT["busy"] = "starting manual drive"
    reverse = min(speed, setting_float("MAX_REVERSE_THROTTLE", 0.5))
    settings = f"TELEOP_MAX_SPEED={speed!r};TELEOP_MAX_REVERSE={reverse!r}"
    _abort.clear()
    run = {"speed": speed, "stop_m": None, "lane_changes": False, "record": name if record else None,
           "tune": f"manual (PS5 controller), forward max {speed:g}, reverse max {reverse:g}", "started": time.strftime("%H:%M:%S"), "result": "starting"}
    ROBOT["run"] = run

    def job():
        try:
            if ROBOT["mode"] == "stopped":
                _start_sensors()
                time.sleep(10)
            if _abort.is_set():
                run["result"] = "aborted before start"
                return
            if record:
                _start_bag(name)
                time.sleep(2)
            dexec_bg("ros2 run amr_control teleop", "teleop", settings)
            with _lock:
                ROBOT["mode"] = "driving"
            run["result"] = "manual: drive with the controller, Stop or E-STOP to end"
            log(f"manual drive: left stick steers, R2 forward (max {speed:g}), L2 reverse (max {reverse:g}), Circle = E-STOP")
        except Exception as exc:  # noqa: BLE001
            run["result"] = f"error: {exc}"
            log(f"manual drive error: {exc}")
        finally:
            ROBOT["busy"] = ""
    threading.Thread(target=job, daemon=True).start()
    return 200, "Starting manual drive (about 12 s if the sensors are off). The car follows the controller."


def reset_odometry():
    """Restart odometry and localization: /odom back to x = 0, y = 0, heading 0 where the car
    stands now, and localization back to its start pose. Refused while driving."""
    with _lock:
        if ROBOT["busy"] or ROBOT["mode"] == "driving":
            return 409, f"Not while {ROBOT['busy'] or 'driving'}."
        if ROBOT["mode"] == "stopped":
            return 409, "The sensors are not running: Start sensors begins at zero anyway."
        ROBOT["busy"] = "resetting odometry"

    def job():
        try:
            for n in ("odometry", "localization"):
                dexec(f"pkill -INT -f lib/amr_control/{n}", 5)
            for _ in range(10):
                if not running("lib/amr_control/odometry|lib/amr_control/localization"):
                    break
                time.sleep(0.3)
            else:
                dexec("pkill -KILL -f 'lib/amr_control/odometry|lib/amr_control/localization'", 5)
            for n in ("odometry", "localization"):
                dexec_bg(f"ros2 run amr_control {n}", n)
            time.sleep(3)
            log("odometry reset: x = 0, y = 0, heading 0 here; localization back to its start pose")
        finally:
            ROBOT["busy"] = ""
    threading.Thread(target=job, daemon=True).start()
    return 200, "Resetting odometry (about 4 s). Keep the car where it should count as the start."


def stop_all():
    _abort.set()
    with _lock:
        ROBOT["busy"] = "stopping"

    def job():
        try:
            dexec("pkill -INT -f 'lib/amr_control/(drive_controller|teleop)'", 5)
            if ROBOT["recording"]:
                _stop_bag()
            dexec(f"pkill -INT -f '{NODE_PATTERN}'", 5)
            for _ in range(10):
                if not running(NODE_PATTERN):
                    break
                time.sleep(0.5)
            else:
                dexec(f"pkill -KILL -f '{NODE_PATTERN}'", 5)
            dexec("rm -f /tmp/*.log", 5)
            with _lock:
                ROBOT["mode"] = "stopped"
            log("all robot nodes stopped")
        finally:
            ROBOT["busy"] = ""
    threading.Thread(target=job, daemon=True).start()
    return 200, "Stopping all robot nodes (and saving any recording)."


def controller_state():
    try:
        for j in sorted(os.listdir("/sys/class/input")):
            if j.startswith("js"):
                with open(f"/sys/class/input/{j}/device/name") as f:
                    name = f.read().strip()
                if "Motion" not in name:
                    return f"{name} ({j})"
    except OSError:
        pass
    return ""


def robot_state():
    return {"mode": ROBOT["mode"], "busy": ROBOT["busy"], "run": ROBOT["run"],
            "recording": ROBOT["recording"], "armed": ROBOT["armed"], "log": list(LOG)[-12:],
            "controller": controller_state()}


# ---------- recordings ----------
def list_bags():
    out = []
    if os.path.isdir(BAGS):
        for d in sorted(os.listdir(BAGS), key=lambda n: -os.path.getmtime(os.path.join(BAGS, n))):
            p = os.path.join(BAGS, d)
            if os.path.isdir(p) and NAME_RE.match(d):
                size = sum(os.path.getsize(os.path.join(r, f)) for r, _, fs in os.walk(p) for f in fs)
                out.append({"name": d, "size_mb": round(size / 1e6, 1),
                            "date": time.strftime("%d %b %H:%M", time.localtime(os.path.getmtime(p)))})
    return out


def bag_path(name):
    if not NAME_RE.match(name):
        return None
    p = os.path.join(BAGS, name)
    return p if os.path.isdir(p) else None


def stream_bag(name, wfile):
    with tarfile.open(fileobj=wfile, mode="w|gz") as tar:
        tar.add(bag_path(name), arcname=name)


def setting_float(name, default):
    """A number from settings.py (the panel runs outside the container, so it reads the file)."""
    try:
        for line in open(os.path.join(WS, "src/amr_control/amr_control/settings.py")):
            m = re.match(rf"^{name}\s*=\s*([0-9.]+)", line)
            if m:
                return float(m.group(1))
    except OSError:
        pass
    return default


# ---------- run settings (panel fields, this run only, never written to files) ----------
# name: (label, min, max, step). Sent as AMR_SETTINGS to every node of the run.
TUNE_KEYS = {
    "LANE_CHANGE_SPEED": ("Lane change speed (0-1)", 0.1, 1.0, 0.05),
    "LANE_CHANGE_LENGTH_M": ("Lane change length (m)", 1.4, 3.0, 0.1),
    "LANE_CHANGE_SETTLE_M": ("Settle after change (m)", 0.0, 1.5, 0.1),
    "SWITCH_RANGE": ("Switch distance (m)", 1.0, 3.0, 0.1),
    "THROTTLE_RAMP_PER_S": ("Throttle ramp, 0 -> full (s)", 0.1, 2.0, 0.05),
    "HIWONDER_ACCEL": ("Motor board accel, 0 -> full (s)", 0.05, 2.0, 0.05),
    "HIWONDER_DECEL": ("Motor board decel, full -> 0 (s)", 0.05, 2.0, 0.05),
    "CAM_DELAY_S": ("Camera delay compensation (s, 0 = off)", 0.0, 0.6, 0.05),
}
BOARD_KEYS = ("HIWONDER_ACCEL", "HIWONDER_DECEL")   # read by robot_driver (sensor stack)
# ramps are entered as seconds 0 <-> full; settings.py stores rates
FULL = {"THROTTLE_RAMP_PER_S": 1.0, "HIWONDER_ACCEL": 62.25, "HIWONDER_DECEL": 62.25}   # 62.25 = HIWONDER_MAX_SPEED


def to_field(k, v):
    return None if v is None else (round(FULL[k] / v, 3) if k in FULL else v)


def to_setting(k, x):
    return round(FULL[k] / x, 3) if k in FULL else x


def tune_defaults():
    return [[k, lab, lo, hi, st, to_field(k, setting_float(k, None))] for k, (lab, lo, hi, st) in TUNE_KEYS.items()]


def parse_tune(get):
    """Panel fields -> {setting name: value}; only values that differ from settings.py. Error text or dict."""
    out = {}
    for k, (lab, lo, hi, _) in TUNE_KEYS.items():
        v = get("t_" + k)
        if v == "":
            continue
        try:
            x = float(v)
        except ValueError:
            return f"{lab}: not a number."
        if not lo <= x <= hi:
            return f"{lab}: must be {lo} to {hi}."
        if x != to_field(k, setting_float(k, None)):
            out[k] = to_setting(k, x)
    return out


def tune_text(tune):
    return ", ".join(f"{k}={v:g}" + (f" ({FULL[k] / v:.2f} s)" if k in FULL else "")
                     for k, v in tune.items()) if tune else "file settings"


# ---------- settings view ----------
SETTING_KEYS = ["FULL_SPEED", "LANE_CHANGE_SPEED", "STOP_RANGE",
                "SWITCH_RANGE", "LANE_CHANGE_LENGTH_M", "LANE_CHANGE_SETTLE_M", "THROTTLE_RAMP_PER_S", "STOP_DISTANCE_M", "START_DELAY", "LANE_LOST_TIMEOUT",
                "STANLEY_K", "STANLEY_HEADING_GAIN", "STANLEY_YAW_DAMP", "PREDICT_YAW_DAMP", "STEER_SOURCE", "CAM_DELAY_S", "STEERING_MAX_DEG",
                "SERVO_CENTER_DEG", "SERVO_LEFT_DEG", "SERVO_RIGHT_DEG", "HIWONDER_MAX_SPEED",
                "HIWONDER_ACCEL", "HIWONDER_DECEL", "WHEEL_DIAMETER", "WHEELBASE_M", "LANE_LOOKAHEAD_M", "TASK_MODE",
                "LOCALIZATION_ENABLED"]
YAML_KEYS = ["threshold_mode", "lane_width", "lookahead", "n_lanes", "start_lane", "bev_x_min", "bev_x_max"]


def settings_view():
    vals = {}
    try:
        for line in open(os.path.join(WS, "src/amr_control/amr_control/settings.py")):
            m = re.match(r"^([A-Z_][A-Z0-9_]*)\s*=\s*([^#\n]*)", line)
            if m and m.group(1) in SETTING_KEYS:
                vals[m.group(1)] = m.group(2).strip()
        for line in open(os.path.join(WS, "src/amr_perception/config/lane_detector.yaml")):
            m = re.match(r"^\s+([a-z_]+):\s*([^#\n]*)", line)
            if m and m.group(1) in YAML_KEYS:
                vals["lane: " + m.group(1)] = m.group(2).strip()
    except OSError as exc:
        vals["error"] = str(exc)
    order = SETTING_KEYS + ["lane: " + k for k in YAML_KEYS]
    return [[k, vals[k]] for k in order if k in vals]
