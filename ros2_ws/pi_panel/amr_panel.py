#!/usr/bin/env python3
"""AMR Pi control panel: E-STOP, robot stack control and drive runs, live view, recordings,
settings view, system status, reboot / power off. Robot parts live in amr_robot.py.

Runs on the Pi host (not in the container) as the systemd service amr-panel, port 8080.
Open http://<pi-ip>:8080 from the laptop. Actions need the key in /etc/amr-panel.key.
Standard library only.

Reliability:
- Status is gathered by one background thread every 2 s with short timeouts; requests only
  read the cached copy, so a hung command (docker, vcgencmd) can never block the page.
- Only one action at a time; once a reboot / power-off starts, every later action is refused.
- Reboot / power-off escalate if a clean shutdown stalls: clean request now, forced (services
  killed, disks still unmounted) after 60 s, immediate after another 30 s. The escalation runs
  as its own transient unit outside the shutdown ordering, so it survives the shutdown itself.
- Every request has a socket timeout and every handler answers even on an internal error.
"""

import hmac
import json
import os
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs

import amr_robot as robot

PORT = int(os.environ.get("AMR_PANEL_PORT", "8080"))
KEY_FILE = os.environ.get("AMR_PANEL_KEY_FILE", "/etc/amr-panel.key")
CONTAINER = "amr_ros2"
STATUS_PERIOD_S = 2.0   # system status + I2C scan refresh (s)
CMD_TIMEOUT_S = 3.0


def sh(cmd, timeout=CMD_TIMEOUT_S):
    try:
        out = subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=timeout)
        return (out.stdout or out.stderr).strip()
    except subprocess.TimeoutExpired:
        return "timeout"
    except Exception as exc:  # noqa: BLE001
        return f"error: {exc}"


def read_key():
    try:
        with open(KEY_FILE) as f:
            return f.read().strip()
    except OSError:
        return ""


def pin_level(lines, gpio):
    for line in lines:
        if line.strip().startswith(f"{gpio}:"):
            return "high" if "| hi" in line else "LOW"
    return "unknown"


I2C_NAMES = {0x34: "motor board", 0x68: "IMU", 0x69: "IMU"}
I2C_EXPECTED = (0x34, 0x68)


def i2c_scan(bus=1):
    """Addresses that answer on /dev/i2c-<bus> (read-byte probe, like i2cdetect -r). The kernel
    serialises bus access, so this is safe while the nodes use the bus."""
    try:
        from smbus2 import SMBus
    except ImportError:
        return "smbus2 missing"
    found = []
    try:
        with SMBus(bus) as b:
            for a in range(0x08, 0x78):
                try:
                    b.read_byte(a)
                    found.append(a)
                except OSError:
                    pass
    except OSError as exc:
        return f"bus error: {exc}"
    parts = [f"0x{a:02X} {I2C_NAMES.get(a, '')}".strip() for a in found]
    missing = [f"0x{a:02X} {I2C_NAMES[a]}" for a in I2C_EXPECTED if a not in found
               and not (a == 0x68 and 0x69 in found)]
    out = ", ".join(parts) or "nothing"
    return out + (f" | MISSING: {', '.join(missing)}" if missing else "")


def gather_status():
    temp = sh("cat /sys/class/thermal/thermal_zone0/temp")
    pins = sh("pinctrl get 2,3").splitlines()
    return {
        "hostname": sh("hostname"),
        "ip": " ".join(i for i in sh("hostname -I").split() if not i.startswith("172.17.")),   # drop the Docker bridge
        "uptime": sh("uptime -p"),
        "load": sh("cut -d' ' -f1-3 /proc/loadavg"),
        "cpu_temp_c": f"{int(temp) / 1000:.1f}" if temp.isdigit() else temp,
        "throttled": sh("vcgencmd get_throttled").replace("throttled=", ""),
        "memory": sh("free -h | awk '/Mem:/{print $3\" used of \"$2}'"),
        "disk": sh("df -h / | awk 'NR==2{print $3\" used of \"$2}'"),
        "i2c_sda": pin_level(pins, 2),
        "i2c_scl": pin_level(pins, 3),
        "i2c_devices": i2c_scan(),
        "container": sh(f"docker inspect -f '{{{{.State.Status}}}}' {CONTAINER}") or "missing",
    }


_status = {"state": "starting"}
_status_lock = threading.Lock()


def status_loop():
    global _status
    while True:
        try:
            s = gather_status()
        except Exception as exc:  # noqa: BLE001
            s = {"error": str(exc)}
        s["state"] = STATE["now"]
        try:
            robot.sync_mode()
            robot.ensure_bridge()
        except Exception as exc:  # noqa: BLE001
            print(f"robot sync: {exc}", flush=True)
        s["age_s"] = 0
        s["_t"] = time.monotonic()
        with _status_lock:
            _status = s
        time.sleep(STATUS_PERIOD_S)


def current_status():
    with _status_lock:
        s = dict(_status)
    if "_t" in s:
        s["age_s"] = round(time.monotonic() - s.pop("_t"), 1)
    s["state"] = STATE["now"]
    return s


# ---------- actions ----------
STATE = {"now": "idle"}          # idle | restarting container | rebooting | powering off
_action_lock = threading.Lock()
_auth_lock = threading.Lock()


def _escalate(verb):
    """Start a watchdog unit that forces the reboot / power-off if the clean one stalls."""
    script = (f"sleep 60; sync; systemctl {verb} --force; "
              f"sleep 30; sync; systemctl {verb} --force --force")
    unit = f"amr-panel-escalate-{int(time.time())}"
    return subprocess.run(
        ["systemd-run", f"--unit={unit}", "--no-block", "--collect",
         "-p", "DefaultDependencies=no", "/bin/sh", "-c", script],
        capture_output=True, text=True, timeout=10).returncode == 0


ROS_ENV = "source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash"
NODE_PATTERN = "ros2 launch|ros2 run|lib/amr_control/|lib/amr_perception/|camera_node"


def park_robot():
    """Before a reboot / power-off: stop the ROS nodes, zero the motors and put the steering
    servo at its centre, so nothing snaps or runs on the next power-up. Every step has a
    timeout and failures are skipped: the shutdown must never wait on this (about 20 s max)."""
    def run(cmd, timeout):
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
            return r.returncode
        except Exception as exc:  # noqa: BLE001
            print(f"park: {cmd[-1][:60]}: {exc}", flush=True)
            return -1

    if sh(f"docker inspect -f '{{{{.State.Running}}}}' {CONTAINER}") != "true":
        print("park: container not running, skipped", flush=True)
        return
    # 1. stop the nodes cleanly (robot_driver centres the servo and zeroes the motors on exit)
    run(["docker", "exec", CONTAINER, "pkill", "-INT", "-f", NODE_PATTERN], 5)
    for _ in range(10):
        if run(["docker", "exec", CONTAINER, "pgrep", "-f", NODE_PATTERN], 5) != 0:
            break
        time.sleep(0.5)
    else:
        run(["docker", "exec", CONTAINER, "pkill", "-KILL", "-f", NODE_PATTERN], 5)
    # 2. motors to zero on the Hiwonder board (speed and PWM), in case a node died uncleanly
    run(["docker", "exec", CONTAINER, "python3", "-c",
         "import sys; sys.path.insert(0, '/ros2_ws/src/amr_control')\n"
         "from amr_control import i2c_bus as b\n"
         "d = b.I2CDevice(1, 0x34, retries=2)\n"
         "b.hiwonder_set_speed(d, [0, 0, 0, 0]); b.hiwonder_set_pwm(d, [0, 0, 0, 0])"], 6)
    # 3. steering servo to its centre angle (SERVO_CENTER_DEG), held 2 s
    rc = run(["docker", "exec", CONTAINER, "bash", "-c",
              f"{ROS_ENV} && timeout 6 ros2 run amr_control servo_test "
              "$(python3 -c \"import sys; sys.path.insert(0, '/ros2_ws/src/amr_control'); "
              "from amr_control import settings as S; print(S.SERVO_CENTER_DEG)\")"], 12)
    print(f"park: nodes stopped, motors zeroed, servo centred (rc={rc})", flush=True)


def do_shutdown(verb):
    try:
        if not _escalate(verb):
            print("escalation unit failed to start; clean request only", flush=True)
        park_robot()
        subprocess.run(["systemctl", verb, "--no-block"], timeout=10)
    except Exception as exc:  # noqa: BLE001
        print(f"{verb} request failed: {exc}; forcing", flush=True)
        os.system(f"sync; systemctl {verb} --force")


def do_restart_container():
    try:
        sh(f"docker restart -t 10 {CONTAINER}", timeout=60)
    finally:
        STATE["now"] = "idle"


ACTIONS = {
    # name: (state while running, reply, function, final)
    "reboot": ("rebooting", "Parking the robot (servo centre, motors off), then rebooting. The page reconnects in about 1 min.",
               lambda: do_shutdown("reboot"), True),
    "poweroff": ("powering off", "Parking the robot (servo centre, motors off), then powering off. Unplug once the green LED stops blinking.",
                 lambda: do_shutdown("poweroff"), True),
    "restart_container": ("restarting container", "Restarting the ROS container (up to 30 s).",
                          do_restart_container, False),
}


PAGE = """<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>AMR Pi</title>
<style>
:root{--bg:#f6f7f9;--card:#fff;--fg:#1d2330;--mut:#667085;--bad:#b42318;--ok:#067647;--btn:#1d4ed8;--warn:#b54708;--line:#d0d5dd}
@media (prefers-color-scheme:dark){:root{--bg:#111318;--card:#1b1f27;--fg:#e6e8ec;--mut:#98a2b3;--bad:#f97066;--ok:#47cd89;--btn:#3b82f6;--warn:#fdb022;--line:#344054}}
*{box-sizing:border-box}body{font:15px/1.45 system-ui,sans-serif;background:var(--bg);color:var(--fg);margin:0;padding:0 16px 24px}
main{max-width:620px;margin:auto}h1{font-size:20px;margin:12px 0}h2{font-size:16px;margin:0 0 10px}
.card{background:var(--card);border-radius:10px;padding:14px 16px;margin-bottom:12px}
.tune{display:grid;grid-template-columns:1fr 1fr;gap:4px 10px}.tune label{font-size:.85em}
table{width:100%;border-collapse:collapse}td{padding:3px 0;vertical-align:top}td:first-child{color:var(--mut);width:45%}
.badge.padon{background:#1a7f37;color:#fff}.bad{color:var(--bad);font-weight:600}.ok{color:var(--ok)}.warn{color:var(--warn);font-weight:600}.mut{color:var(--mut)}
input,select{width:100%;padding:9px;border-radius:8px;border:1px solid var(--line);background:var(--bg);color:var(--fg);font-size:15px}
label{display:block;font-size:13px;color:var(--mut);margin:6px 0 3px}
.row{display:flex;gap:10px}.row>*{flex:1}.chk{display:flex;align-items:center;gap:8px;margin:8px 0}.chk input{width:auto}
button{width:100%;padding:11px;margin:4px 0;border:0;border-radius:8px;font-size:15px;color:#fff;background:var(--btn);cursor:pointer}
button.danger{background:var(--bad)}button.grey{background:#667085}button:disabled{opacity:.45;cursor:default}
#estopbar{position:sticky;top:0;z-index:5;background:var(--bg);padding:10px 0 6px}
#estop{background:#d92d20;font-size:22px;font-weight:700;padding:16px;letter-spacing:1px}
#topbtns{display:flex;gap:8px}#topbtns button{flex:1;margin:0}#gobtn{background:#1a7f37;color:#fff;font-size:22px;font-weight:700;padding:10px}
.big{font-size:22px;font-weight:700}.badge{display:inline-block;padding:2px 10px;border-radius:12px;font-weight:700;background:var(--line)}
.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}.cell{background:var(--bg);border-radius:8px;padding:8px}
.cell .v{font-size:19px;font-weight:600}.cell .k{font-size:12px;color:var(--mut)}
#camwrap{position:relative;width:100%;aspect-ratio:4/3;border-radius:8px;margin-top:10px;background:#000;overflow:hidden;display:flex;align-items:center;justify-content:center}
#camwrap span{color:#98a2b3;font-weight:700;letter-spacing:2px}#cam{position:absolute;inset:0;width:100%;height:100%;object-fit:contain;display:none}
input:disabled,.seg.off{opacity:.4}.chk.off{opacity:.4}
.log{font:12px/1.4 ui-monospace,monospace;white-space:pre-wrap;color:var(--mut);max-height:160px;overflow:auto}
details summary{cursor:pointer;font-weight:600}a{color:var(--btn)}
button.two{display:flex;flex-direction:column;align-items:center;justify-content:center;text-align:center;line-height:1.25}
button.two small{font-size:12px;opacity:.85;font-weight:400}
.seg{display:flex;border:1px solid var(--line);border-radius:8px;overflow:hidden;margin:4px 0}
.seg button{margin:0;border-radius:0;background:var(--bg);color:var(--fg)}.seg button.on{background:var(--btn);color:#fff;font-weight:600}
.row.mid{align-items:center}.row.mid>label{flex:0 0 auto;margin:0}
@media (max-width:420px){.grid{grid-template-columns:repeat(2,1fr)}}
</style></head><body><main>
<div id="estopbar"><div id="topbtns"><button id="estop" onclick="estop()">E-STOP</button><button class="two" id="gobtn" style="display:none" disabled onclick="goNow()">GO<small>arm a task first</small></button></div></div>
<h1>AMR Pi <span id="mode" class="badge">...</span> <span id="pad" class="badge" title="PS5 controller">no controller</span></h1>

<div class="card"><h2>Live</h2>
<div class="grid">
<div class="cell"><div class="k">Drive state</div><div class="v" id="l_state">-</div></div>
<div class="cell"><div class="k">Offset (cm)</div><div class="v" id="l_off">-</div></div>
<div class="cell"><div class="k">Lane heading (°)</div><div class="v" id="l_hd">-</div></div>
<div class="cell"><div class="k">Steering (°)</div><div class="v" id="l_st">-</div></div>
<div class="cell"><div class="k">Throttle / m/s</div><div class="v" id="l_sp">-</div></div>
<div class="cell"><div class="k">Ultrasonic (m)</div><div class="v" id="l_us">-</div></div>
<div class="cell"><div class="k">Lane ok / index</div><div class="v" id="l_lv">-</div></div>
<div class="cell"><div class="k">Odom x, y, °</div><div class="v" id="l_od" style="font-size:15px">-</div></div>
<div class="cell"><div class="k">Gyro yaw rate (°/s, + left)</div><div class="v" id="l_yr">-</div></div>
<div class="cell"><div class="k">Camera age</div><div class="v" id="l_cam">-</div></div>
<div class="cell"><div class="k">Controller</div><div class="v" id="l_pad">-</div></div>
</div>
<label class="chk"><input type="checkbox" id="showcam" checked> Camera view</label>
<div id="camwrap"><span>CAMERA OFF</span><img id="cam" alt="" onload="this.style.display='block'" onerror="this.style.display='none'"></div>
<label class="chk"><input type="checkbox" id="showloc" checked> Localization view</label>
<canvas id="loc" width="1000" height="170" style="width:100%;background:#111;border-radius:6px"></canvas>
</div>

<div class="card"><h2>Drive</h2>
<label>Panel key</label><input id="key" type="password" placeholder="Panel key" autocomplete="current-password">
<div class="row"><button class="two" onclick="ract('robot_sensors')">Start sensors<small>no driving</small></button>
<button class="grey" onclick="ract('robot_stop')">Stop everything</button></div>
<button class="grey" onclick="if(confirm('Reset odometry to zero here?'))ract('robot_reset_odom')">Reset odometry</button>
<div class="row" style="margin-top:6px">
<div><label>Speed (0–1)</label><input id="speed" type="number" step="0.05" min="0.05" max="1" value="0.3"></div>
<div><label>Stop after (m)</label><input id="dist" type="number" step="0.5" min="0.1" max="50" value="1"></div></div>
<label class="chk" id="lanechgrow"><input type="checkbox" id="lanechg"> Lane changes</label>
<div class="row mid"><label class="chk"><input type="checkbox" id="record" checked> Record</label>
<input id="name" placeholder="name (optional)"></div>
<details id="tunebox"><summary>Run settings (this run only; blank or file value = settings.py)</summary>
<div id="tune" class="tune"></div><button class="grey" onclick="loadTune(1)">Reset to settings.py</button></details>
<label>Run</label>
<div class="seg" id="runmode"><button data-v="d" class="on" onclick="setRun('d')">Test drive</button><button data-v="1" onclick="setRun('1')">Task 1</button><button data-v="2" onclick="setRun('2')">Task 2</button><button data-v="m" onclick="setRun('m')">Manual</button></div>
<label>Task 2 start lane</label>
<div class="seg" id="startlane"><button data-v="1" onclick="lane(1)">Left</button><button data-v="0" class="on" onclick="lane(0)">Right</button></div>
<button class="danger two" id="startbtn" onclick="startRun()">Start test drive<small>sensors + drive controller</small></button>
<div id="rmsg" class="mut" style="min-height:1.4em"></div>
<div id="run"></div>
<div class="log" id="log"></div>
</div>

<div class="card"><h2>Recordings</h2><div id="bags" class="mut">-</div></div>

<div class="card"><details><summary>Active settings</summary>
<table id="settings"></table></details></div>

<div class="card"><h2>System</h2><table id="st"><tr><td>Loading</td><td></td></tr></table>
<button onclick="act('restart_container','Restart the ROS container? Running nodes stop.')">Restart container</button>
<button class="danger" onclick="act('reboot','Reboot the Pi? The robot is parked first.')">Reboot Pi</button>
<button class="danger" onclick="act('poweroff','Power off the Pi? You will need to unplug and replug it to start it again.')">Power off Pi</button>
<div id="msg" class="mut" style="min-height:1.4em"></div></div>

<script>
const L={state:"Panel",hostname:"Host",ip:"IP",uptime:"Up",load:"Load",cpu_temp_c:"CPU temp (C)",
throttled:"Throttled",memory:"Memory",disk:"Disk",container:"ROS container",
i2c_sda:"I2C SDA",i2c_scl:"I2C SCL",i2c_devices:"I2C devices"};
const $=id=>document.getElementById(id);let mode="stopped";
function esc(s){return String(s??"").replace(/[&<>"]/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"}[c]))}
async function get(u,ms){const c=new AbortController();setTimeout(()=>c.abort(),ms||2500);return (await fetch(u,{signal:c.signal,cache:"no-store"})).json()}
async function post(u,body,ms){const c=new AbortController();setTimeout(()=>c.abort(),ms||8000);
const r=await fetch(u,{method:"POST",signal:c.signal,headers:{"Content-Type":"application/x-www-form-urlencoded"},body:body||"x=1"});return [r.ok,await r.text()]}
async function estop(){$("estop").textContent="E-STOP: sending...";
try{const [ok,t]=await post("/estop","x=1",10000);$("rmsg").textContent=t}catch(e){$("rmsg").textContent="E-STOP: no answer from the Pi - use the 12 V switch!"}
$("estop").textContent="E-STOP"}
function kv(extra){return "key="+encodeURIComponent($("key").value)+(extra||"")}
let TUNE=[];async function loadTune(reset){try{TUNE=await get("/tune");$("tune").innerHTML=TUNE.map(([k,lab,lo,hi,st,v])=>
`<div><label>${esc(lab)}</label><input id="t_${k}" type="number" min="${lo}" max="${hi}" step="${st}" value="${v??""}" oninput="tuneMark()"></div>`).join("");tuneMark()}catch(e){}}
function tuneQ(){return TUNE.map(([k])=>"&t_"+k+"="+encodeURIComponent($("t_"+k).value)).join("")}
function tuneDiff(){return TUNE.filter(([k,,,,,v])=>$("t_"+k).value!==""&&+$("t_"+k).value!==v).map(([k])=>k+"="+$("t_"+k).value)}
function tuneMark(){TUNE.forEach(([k,,,,,v])=>{const e=$("t_"+k);e.style.outline=e.value!==""&&+e.value!==v?"2px solid #f59f00":""})}
async function ract(a){$("rmsg").textContent="Sending...";
try{const [ok,t]=await post("/action",kv("&action="+a));$("rmsg").textContent=t}catch(e){$("rmsg").textContent="No answer from the Pi."}}
async function drive(){const sp=$("speed").value,d=$("dist").value;
const td=tuneDiff();if(!confirm("Start driving at "+sp+(d?" for "+d+" m":" with NO distance limit")+(td.length?" | Changed: "+td.join(", "):"")+"? Car in the lane, path clear, 12 V switch in reach."))return;
await ract2("robot_drive","&speed="+sp+"&dist="+d+"&lane_changes="+($("lanechg").checked?1:0)+"&record="+($("record").checked?1:0)+"&name="+encodeURIComponent($("name").value)+tuneQ())}
let runMode="d";const RUNS={d:["Start test drive","uses every box above"],1:["Arm Task 1","loads everything, car waits for GO"],2:["Arm Task 2","loads everything, car waits for GO"],m:["Start manual drive","PS5: stick steers, R2 forward, L2 reverse, both up to Speed"]};
function setRun(v){runMode=v;document.querySelectorAll("#runmode button").forEach(b=>b.classList.toggle("on",b.dataset.v==v));
const t=v!="d";$("dist").disabled=t;$("lanechg").disabled=t;$("lanechgrow").classList.toggle("off",t);
$("startlane").classList.toggle("off",v!="2");document.querySelectorAll("#startlane button").forEach(b=>b.disabled=v!="2");
$("startbtn").innerHTML=RUNS[v][0]+"<small>"+RUNS[v][1]+"</small>"}
function startRun(){runMode=="d"?drive():runMode=="m"?manual():task(+runMode)}
async function manual(){if(!confirm("Start manual drive at max speed "+$("speed").value+"? The car follows the PS5 controller."))return;await ract2("robot_teleop","&speed="+$("speed").value+"&record="+($("record").checked?1:0)+"&name="+encodeURIComponent($("name").value))}
let startLane="0";function lane(v){startLane=String(v);document.querySelectorAll("#startlane button").forEach(b=>b.classList.toggle("on",b.dataset.v==startLane))}
async function task(n){const sp=$("speed").value,ln=n==2?startLane:"0";
const td=tuneDiff();if(!confirm("Arm Task "+n+" at "+sp+(n==2?", "+(ln=="1"?"LEFT":"right")+" lane":"")+(td.length?" | Changed: "+td.join(", "):"")+"? The car stays still until GO."))return;
await ract2("robot_task","&task="+n+"&speed="+sp+"&start_lane="+ln+"&record="+($("record").checked?1:0)+"&name="+encodeURIComponent($("name").value)+tuneQ())}
async function goNow(){$("gobtn").disabled=true;await ract2("robot_go","")}
async function ract2(a,x){$("rmsg").textContent="Sending...";
try{const [ok,t]=await post("/action",kv("&action="+a+x));$("rmsg").textContent=t}catch(e){$("rmsg").textContent="No answer from the Pi."}}
async function act(a,q){if(!confirm(q))return;$("msg").textContent="Sending...";
try{const [ok,t]=await post("/action",kv("&action="+a));$("msg").textContent=t}catch(e){$("msg").textContent="No answer from the Pi. Check the status before trying again."}}
async function loadStatus(){try{const s=await get("/status");
$("st").innerHTML=Object.keys(L).map(k=>{let bad=(k=="throttled"&&s[k]!="0x0")||(k=="container"&&s[k]!="running")||(k=="state"&&s[k]!="idle")||(k=="i2c_devices"&&/MISSING|error|missing/.test(s[k]||""));
return `<tr><td>${L[k]}</td><td class="${bad?'bad':'ok'}">${esc(s[k])}</td></tr>`}).join("")}
catch(e){$("st").innerHTML="<tr><td>Pi not reachable</td><td class='bad'>retrying</td></tr>"}}
async function loadRobot(){try{const r=await get("/robot");if(r.mode!=lastMode&&r.mode!="stopped"){locTrail=[];odoTrail=[]}lastMode=r.mode;mode=r.mode;runTask=r.run&&r.run.task?r.run.task:0;
const g=$("gobtn");g.disabled=!r.armed;g.style.display=r.armed?"":"none";g.innerHTML="GO"+"<small>"+(r.armed?"Task "+r.armed+" armed: car moves at once":"arm a task first")+"</small>";
$("pad").textContent=r.controller?"controller connected":"no controller";$("pad").className="badge "+(r.controller?"padon":"");$("pad").title=r.controller||"PS5 controller not connected";$("mode").textContent=r.busy?r.busy:r.mode;$("mode").className="badge "+(r.mode=="driving"?"bad":r.mode=="sensors"?"warn":"");
let h="";if(r.run){const u=r.run;h=`<table><tr><td>Last drive</td><td>${esc(u.started)}: speed ${esc(u.speed)}, stop ${u.stop_m??"none"} m, lane changes ${u.lane_changes?"on":"off"}, ${esc(u.tune??"")}</td></tr>
<tr><td>Result</td><td class="${/SAFETY|error|lost|E-STOP/.test(u.result)?'bad':''}">${esc(u.result)}</td></tr>${u.record?`<tr><td>Recording</td><td>${esc(u.record)}</td></tr>`:""}</table>`}
$("run").innerHTML=h;$("log").textContent=r.log.join("\\n")}catch(e){$("mode").textContent="offline"}}
function f(v,d){return v===undefined||v===null?"-":(typeof v=="number"&&d!==undefined?v.toFixed(d):v)}
async function loadLive(){try{const l=await get("/live",1500);try{drawLoc(l)}catch(e){}
if(l.bridge){["l_state","l_off","l_hd","l_yr","l_st","l_sp","l_us","l_lv","l_od","l_cam"].forEach(i=>$(i).textContent="-");$("l_state").textContent=mode=="stopped"?"stack off":"waiting";return}
const a=l.age_s||{},old=k=>a[k]===undefined||a[k]>2;
const set=(i,v,k)=>{$(i).textContent=old(k)?"-":v};
set("l_state",l.state,"state");const s=$("l_state");s.className="v "+(/OBSTACLE|LOST/.test(l.state)?"bad":l.state=="FOLLOW"||l.state=="CHANGING"?"warn":"");
set("l_off",f(l.lane_offset_cm,1),"lane_offset_cm");set("l_hd",f(l.lane_heading_deg,1),"lane_heading_deg");
set("l_st",f(l.steering_deg,1),"steering_deg");set("l_yr",f(l.yaw_rate_dps,1),"yaw_rate_dps");set("l_sp",f(l.throttle,2)+" / "+f(l.speed_mps,2),"speed_mps");
$("l_us").textContent=old("ultrasonic_m")?"-":(l.ultrasonic_m===null?"nothing":f(l.ultrasonic_m,2));
$("l_us").className="v "+(l.ultrasonic_m!==null&&l.ultrasonic_m<0.4?"bad":"");
set("l_lv",(l.lane_valid?"yes":"NO")+" / "+f(l.lane_index),"lane_valid");
set("l_od",l.odom?l.odom.join(", "):"-","odom");$("l_cam").textContent=l.camera_age_s==null?"-":l.camera_age_s+" s";$("l_pad").textContent=l.teleop==null?"-":l.teleop}catch(e){}}
let locTrail=[],odoTrail=[],runTask=0,lastMode="";
function drawLoc(l){const c=$("loc");if(!$("showloc").checked){c.style.display="none";return}c.style.display="block";
const g=c.getContext("2d"),W=c.width,H=c.height,x0=-0.4,x1=10.4,y0=-0.15,y1=0.95;
const X=x=>(x-x0)/(x1-x0)*W,Y=y=>H-(y-y0)/(y1-y0)*H;g.clearRect(0,0,W,H);
g.fillStyle="#222";g.fillRect(X(0),Y(0.8),X(10)-X(0),Y(0)-Y(0.8));
g.strokeStyle="#ddd";g.lineWidth=2;[0,0.4,0.8].forEach(y=>{g.beginPath();g.moveTo(X(0),Y(y));g.lineTo(X(10),Y(y));g.stroke()});
g.fillStyle="#888";g.font="11px sans-serif";for(let m=0;m<=10;m+=1){g.fillText(m+"m",X(m)-6,H-2)}
if(runTask==2){g.strokeStyle="#a33";g.lineWidth=2;g.strokeRect(X(4)-6,Y(0.2)-10,12,20);g.strokeRect(X(8)-6,Y(0.6)-10,12,20)}
const P=l.particles||[];g.fillStyle="rgba(80,170,255,0.55)";P.forEach(p=>g.fillRect(X(p[0])-1.5,Y(p[1])-1.5,3,3));
if(l.odom){odoTrail.push([l.odom[0],l.odom[1]+0.2]);if(odoTrail.length>400)odoTrail.shift()}
if(l.loc){locTrail.push([l.loc[0],l.loc[1]]);if(locTrail.length>400)locTrail.shift()}
const tr=(a,col)=>{if(a.length<2)return;g.strokeStyle=col;g.lineWidth=1.5;g.beginPath();a.forEach((p,i)=>i?g.lineTo(X(p[0]),Y(p[1])):g.moveTo(X(p[0]),Y(p[1])));g.stroke()};
tr(odoTrail,"#e0a020");tr(locTrail,"#3fd07f");
if(l.loc){const [x,y,th,sx,sy]=l.loc,cx=X(x),cy=Y(y),r=th*Math.PI/180;
g.strokeStyle="rgba(63,208,127,0.8)";g.beginPath();g.ellipse(cx,cy,Math.max(2,2*sx/(x1-x0)*W),Math.max(2,2*sy/(y1-y0)*H),0,0,6.3);g.stroke();
g.fillStyle="#3fd07f";g.beginPath();g.moveTo(cx+14*Math.cos(r),cy-14*Math.sin(r)*3);g.lineTo(cx-6*Math.sin(r)*1,cy-6*Math.cos(r)*1);g.lineTo(cx+6*Math.sin(r),cy+6*Math.cos(r));g.fill();
}}
function camTick(){if($("showcam").checked&&mode!="stopped"){$("cam").src="/camera.jpg?t="+Date.now()}else{$("cam").style.display="none"}}
async function loadBags(){try{const b=await get("/bags");
$("bags").innerHTML=b.length?"<table>"+b.map(x=>`<tr><td><a href="/bags/${encodeURIComponent(x.name)}.tar.gz">${esc(x.name)}</a></td><td>${x.size_mb} MB, ${esc(x.date)}</td></tr>`).join("")+"</table>":"No recordings yet."}catch(e){}}
async function loadSettings(){try{const s=await get("/settings");$("settings").innerHTML=s.map(([k,v])=>`<tr><td>${esc(k)}</td><td>${esc(v)}</td></tr>`).join("")}catch(e){}}
loadStatus();loadRobot();loadLive();loadBags();loadSettings();loadTune();
setRun("d");setInterval(loadStatus,2000);setInterval(loadRobot,1000);setInterval(loadLive,500);setInterval(camTick,500);setInterval(loadBags,10000);setInterval(loadSettings,30000);
</script></main></body></html>"""


class Handler(BaseHTTPRequestHandler):
    timeout = 10                 # a stuck client cannot hold a thread
    server_version = "amr-panel"

    def _send(self, code, body, ctype="text/plain; charset=utf-8"):
        try:
            data = body.encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)
        except OSError:
            pass                 # client went away

    def _send_bytes(self, code, data, ctype):
        try:
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)
        except OSError:
            pass

    def do_GET(self):
        try:
            if self.path == "/":
                self._send(200, PAGE, "text/html; charset=utf-8")
            elif self.path == "/status":
                self._send(200, json.dumps(current_status()), "application/json")
            elif self.path == "/robot":
                self._send(200, json.dumps(robot.robot_state()), "application/json")
            elif self.path == "/live":
                self._send(200, json.dumps(robot.live()), "application/json")
            elif self.path.startswith("/camera.jpg"):
                code, body, ctype = robot.bridge_get("/camera.jpg", 1.0)
                self._send_bytes(code or 503, body or b"no camera", ctype or "text/plain")
            elif self.path == "/tune":
                self._send(200, json.dumps(robot.tune_defaults()), "application/json")
            elif self.path == "/settings":
                self._send(200, json.dumps(robot.settings_view()), "application/json")
            elif self.path == "/bags":
                self._send(200, json.dumps(robot.list_bags()), "application/json")
            elif self.path.startswith("/bags/") and self.path.endswith(".tar.gz"):
                name = self.path[len("/bags/"):-len(".tar.gz")]
                if robot.bag_path(name) is None:
                    return self._send(404, "no such recording")
                self.close_connection = True
                self.send_response(200)
                self.send_header("Content-Type", "application/gzip")
                self.send_header("Content-Disposition", f'attachment; filename="{name}.tar.gz"')
                self.end_headers()
                robot.stream_bag(name, self.wfile)
            else:
                self._send(404, "not found")
        except Exception as exc:  # noqa: BLE001
            self._send(500, f"panel error: {exc}")

    def do_POST(self):
        try:
            self._post()
        except Exception as exc:  # noqa: BLE001
            self._send(500, f"panel error: {exc}")

    def _post(self):
        if self.path == "/estop":                # no key, never refused
            print(f"{self.client_address[0]} -> E-STOP", flush=True)
            return self._send(200, robot.estop())
        if self.path != "/action":
            return self._send(404, "not found")
        try:
            n = int(self.headers.get("Content-Length", 0))
        except ValueError:
            n = 0
        if n <= 0 or n > 4096:
            return self._send(400, "Bad request")
        form = parse_qs(self.rfile.read(n).decode(errors="replace"))
        action = form.get("action", [""])[0]
        key = form.get("key", [""])[0].strip()

        real = read_key()
        if not real:
            return self._send(503, "No panel key on the Pi (/etc/amr-panel.key)")
        with _auth_lock:                       # one guess per second, across all clients
            if not hmac.compare_digest(key.encode(), real.encode()):
                time.sleep(1)
                return self._send(403, "Wrong key")
        if action.startswith("robot_"):
            if STATE["now"] != "idle":
                return self._send(409, f"Busy: {STATE['now']}")
            print(f"{self.client_address[0]} -> {action}", flush=True)
            code, msg = self._robot(action, form)
            return self._send(code, msg)
        if action not in ACTIONS:
            return self._send(400, "Unknown action")

        busy_state, reply, fn, final = ACTIONS[action]
        with _action_lock:
            if STATE["now"] != "idle":
                return self._send(409, f"Busy: already {STATE['now']}")
            STATE["now"] = busy_state
        print(f"{self.client_address[0]} -> {action}", flush=True)
        self._send(200, reply)
        # act after the reply has left, in its own thread
        threading.Timer(1.0, fn).start()

    @staticmethod
    def _robot(action, form):
        f = lambda k, d="": form.get(k, [d])[0].strip()  # noqa: E731
        if action == "robot_sensors":
            return robot.start_sensors()
        if action == "robot_stop":
            return robot.stop_all()
        if action == "robot_reset_odom":
            return robot.reset_odometry()
        if action == "robot_drive":
            try:
                speed = float(f("speed", "0.3"))
                dist = float(f("dist")) if f("dist") else None
            except ValueError:
                return 400, "Speed and distance must be numbers."
            tune = robot.parse_tune(f)
            if isinstance(tune, str):
                return 400, tune
            return robot.start_drive(speed, dist, f("lane_changes") == "1", f("record") == "1",
                                     f("name") or time.strftime("run_%m%d_%H%M%S"), tune)
        if action == "robot_go":
            return robot.go_task()
        if action == "robot_teleop":
            try:
                speed = float(f("speed", "0.3"))
            except ValueError:
                return 400, "Speed must be a number."
            return robot.start_teleop(speed, f("record") == "1", f("name") or time.strftime("manual_%m%d_%H%M%S"))
        if action == "robot_task":
            try:
                speed = float(f("speed", "0.3"))
                task = int(f("task", "0"))
                start_lane = int(f("start_lane", "0"))
            except ValueError:
                return 400, "Task, speed and start lane must be numbers."
            tune = robot.parse_tune(f)
            if isinstance(tune, str):
                return 400, tune
            return robot.start_task(task, speed, f("record") == "1",
                                    f("name") or time.strftime(f"task{task}_%m%d_%H%M%S"), start_lane, tune)
        return 400, "Unknown robot action"

    def log_message(self, fmt, *args):
        pass                     # actions are logged explicitly


class Server(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def main():
    threading.Thread(target=status_loop, daemon=True).start()
    while True:                  # retry if the port is not free yet (e.g. right after boot)
        try:
            srv = Server(("0.0.0.0", PORT), Handler)
            break
        except OSError as exc:
            print(f"port {PORT}: {exc}; retrying", flush=True)
            time.sleep(3)
    print(f"AMR panel on port {PORT}", flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    sys.exit(main())
