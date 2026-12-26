import math
import os
import re
import subprocess
import sys
import tempfile
import time

USAGE = ("usage: sim_tool go | place X Y [YAW_DEG] | obstacle add X LANE [NAME] | "
         "obstacle move NAME X LANE | obstacle remove NAME | obstacles")
LANE_Y = {"right": 0.2, "left": 0.6}
BOX = 0.25
ENV = dict(os.environ, IGN_IP="127.0.0.1")


def ign(*args, timeout=10):
    r = subprocess.run(["ign", *args], capture_output=True, text=True, timeout=timeout, env=ENV)
    return r.stdout + r.stderr


def world():
    m = re.search(r"/world/([^/\s]+)/create", ign("service", "-l"))
    if not m:
        sys.exit("No running simulation found (start sim.launch.py; same ROS_LOCALHOST_ONLY/IGN_IP).")
    return m.group(1)


def call(service, reqtype, req, reptype="ignition.msgs.Boolean"):
    out = ign("service", "-s", f"/world/{world()}/{service}", "--reqtype", reqtype, "--reptype", reptype,
              "--timeout", "3000", "--req", req)
    ok = "data: true" in out
    print("ok" if ok else f"failed: {out.strip()}")
    return ok


def lane_y(v):
    return LANE_Y[v] if v in LANE_Y else float(v)


def pose_req(name, x, y, z=0.0, yaw_deg=0.0):
    h = math.radians(yaw_deg) / 2
    return (f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, '
            f"orientation: {{x: 0, y: 0, z: {math.sin(h):.6f}, w: {math.cos(h):.6f}}}")


def go():
    import rclpy
    from std_msgs.msg import Empty
    rclpy.init()
    node = rclpy.create_node("sim_go")
    pub = node.create_publisher(Empty, "/mission/go", 10)
    t0 = time.time()
    while pub.get_subscription_count() == 0 and time.time() - t0 < 5:
        rclpy.spin_once(node, timeout_sec=0.1)
    if pub.get_subscription_count() == 0:
        print("no drive_controller listening on /mission/go (same ROS_DOMAIN_ID / ROS_LOCALHOST_ONLY?)")
    else:
        pub.publish(Empty())
        time.sleep(0.3)
        print("go sent: the car starts now (after START_DELAY, default 0)")
    node.destroy_node()
    rclpy.shutdown()


def obstacles():
    import rclpy
    from tf2_msgs.msg import TFMessage
    rclpy.init()
    node = rclpy.create_node("sim_list")
    got = {}
    node.create_subscription(TFMessage, "/sim/poses", lambda m: got.setdefault("m", m), 10)
    t0 = time.time()
    while "m" not in got and time.time() - t0 < 5:
        rclpy.spin_once(node, timeout_sec=0.1)
    for tf in got.get("m", TFMessage()).transforms:
        if tf.child_frame_id.startswith("obstacle"):
            p = tf.transform.translation
            print(f"{tf.child_frame_id}: x {p.x:.2f} m, y {p.y:.2f} m")
    node.destroy_node()
    rclpy.shutdown()


def main():
    a = sys.argv[1:]
    if not a:
        sys.exit(USAGE)
    if a[0] == "go":
        go()
    elif a[0] == "place" and len(a) >= 3:
        call("set_pose", "ignition.msgs.Pose", pose_req("amr", float(a[1]), float(a[2]), 0.0,
                                                         float(a[3]) if len(a) > 3 else 0.0))
    elif a[0] == "obstacles":
        obstacles()
    elif a[0] == "obstacle" and len(a) >= 2:
        if a[1] == "add" and len(a) >= 4:
            name = a[4] if len(a) > 4 else f"{int(time.time()) % 100000}"
            name = name if name.startswith("obstacle") else f"obstacle_{name}"
            sdf = (f"<?xml version='1.0'?><sdf version='1.8'><model name='{name}'><static>true</static>"
                   f"<link name='l'><collision name='c'><geometry><box><size>{BOX} {BOX} 0.3</size></box>"
                   f"</geometry></collision><visual name='v'><geometry><box><size>{BOX} {BOX} 0.3</size></box>"
                   "</geometry><material><ambient>0.6 0.45 0.3 1</ambient><diffuse>0.6 0.45 0.3 1</diffuse>"
                   "</material></visual></link></model></sdf>")
            with tempfile.NamedTemporaryFile("w", suffix=".sdf", delete=False) as f:
                f.write(sdf)
            req = (f'sdf_filename: "{f.name}", name: "{name}", '
                   f"pose: {{position: {{x: {float(a[2])}, y: {lane_y(a[3])}, z: 0.15}}}}")
            if call("create", "ignition.msgs.EntityFactory", req):
                print(f"added {name}")
        elif a[1] == "move" and len(a) >= 5:
            call("set_pose", "ignition.msgs.Pose", pose_req(a[2], float(a[3]), lane_y(a[4]), 0.15))
        elif a[1] == "remove" and len(a) >= 3:
            call("remove", "ignition.msgs.Entity", f'name: "{a[2]}", type: MODEL')
        else:
            sys.exit(USAGE)
    else:
        sys.exit(USAGE)


if __name__ == "__main__":
    main()
