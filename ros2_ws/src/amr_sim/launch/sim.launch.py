import importlib.util
import math
import os
import random

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

BRIDGE = [
    "/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock",
    "/camera/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image",
    "/imu/data@sensor_msgs/msg/Imu[ignition.msgs.IMU",
    "/sim/ultrasonic_scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan",
    "/sim/ground_truth@nav_msgs/msg/Odometry[ignition.msgs.Odometry",
    "/model/amr/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist",
]
LANE_Y = {"right": 0.2, "left": 0.6}


def parse_obstacles(spec, task, rng):
    spec = spec.strip().lower()
    if spec == "default":
        return None
    if spec == "none":
        return []
    if spec == "random":
        while True:
            xs = sorted(round(rng.uniform(3.0, 9.0), 2) for _ in range(2))
            if xs[1] - xs[0] >= 2.5:
                break
        lanes = [0.2] if task == 1 else [0.2, 0.6]
        return [(x, rng.choice(lanes)) for x in xs]
    out = []
    for item in spec.split(","):
        x, lane = item.split(":")
        out.append((float(x), LANE_Y[lane] if lane in LANE_Y else float(lane)))
    return out


def _setup(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)
    if os.environ.get("ROS_DOMAIN_ID", "0") == "7":
        raise RuntimeError("ROS_DOMAIN_ID=7 is the real robot. Run the sim with e.g. ROS_DOMAIN_ID=77.")
    task = int(lc("task"))
    gui = lc("gui").lower() == "true"
    seed = lc("seed")
    rng = random.Random(int(seed) if seed else None)
    x0, y0, yaw = float(lc("start_x")), float(lc("start_y")), float(lc("start_yaw_deg"))
    if lc("random_start").lower() == "true":
        lane_y = rng.choice([0.2, 0.6]) if task == 2 else 0.2
        y0 = round(lane_y + rng.uniform(-0.08, 0.08), 3)
        yaw = round(rng.uniform(-8.0, 8.0), 1)
    obstacles = parse_obstacles(lc("obstacles"), task, rng)

    sim = get_package_share_directory("amr_sim")
    spec = importlib.util.spec_from_file_location("make_worlds", os.path.join(sim, "worlds", "make_worlds.py"))
    mw = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mw)
    world = mw.write(f"/tmp/amr_sim_task{task}.sdf", task, y0, math.radians(yaw), int(lc("camera_hz")),
                     x0, obstacles, math.radians(float(lc("camera_yaw_err_deg"))))
    obs = mw.DEFAULT_OBSTACLES[task] if obstacles is None else obstacles
    gz_args = f"-r {world}" if gui else f"-r -s --headless-rendering {world}"
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("ros_gz_sim"),
                                                   "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": gz_args}.items())
    extra = ";".join(p for p in [("WAIT_FOR_GO=True" if lc("wait_for_go").lower() == "true" else "WAIT_FOR_GO=False"),
                                 lc("settings")] if p)
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("amr_control"),
                                                   "launch", f"task{task}.launch.py")),
        launch_arguments={"hardware": "false", "use_sim_time": "true", "speed": lc("speed"),
                          "extra_settings": extra,
                          "start_lane": "1" if (task == 2 and y0 > 0.4) else "0"}.items())
    st = {"use_sim_time": True}
    cam_delay = float(lc("camera_delay"))
    bridge = list(BRIDGE)
    cam_remap = ["-r", "/camera/image_raw:=/sim/camera_raw"] if cam_delay > 0 else []
    msg = (f"SIM task {task}: car at x {x0} y {y0} yaw {yaw} deg; obstacles {obs}; settings '{extra}'"
           + ("\n>>> waiting for go:  ros2 run amr_sim sim_tool go" if "WAIT_FOR_GO=True" in extra else ""))
    return [
        LogInfo(msg=msg),
        SetEnvironmentVariable("PYTHONNOUSERSITE", "1"),
        SetEnvironmentVariable("IGN_IP", "127.0.0.1"),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
        gz,
        Node(package="ros_gz_bridge", executable="parameter_bridge",
             arguments=bridge + [f"/world/task{task}/pose/info@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V",
                                 "--ros-args", "-r", f"/world/task{task}/pose/info:=/sim/poses"] + cam_remap,
             parameters=[st], output="screen"),
        Node(package="amr_sim", executable="sim_hardware", output="screen",
             parameters=[st, {"backlash_deg": float(lc("backlash")),
                                     "steer_lag_s": float(lc("steer_lag")), "steer_gain": float(lc("steer_gain")),
                                     "steer_offset_deg": float(lc("steer_offset"))}]),
        Node(package="amr_sim", executable="sim_monitor", output="screen",
             parameters=[st, {"task": task}]),
        Node(package="tf2_ros", executable="static_transform_publisher", name="map_to_track",
             arguments=["--frame-id", "map", "--child-frame-id", "track"], parameters=[st]),
        robot,
    ] + ([Node(package="amr_sim", executable="camera_delay", output="screen",
               parameters=[st, {"delay_s": cam_delay}])] if cam_delay > 0 else []) + ([Node(package="rviz2", executable="rviz2", name="rviz2", output="log",
               arguments=["-d", os.path.join(get_package_share_directory("amr_control"), "rviz", "amr.rviz")],
               parameters=[st])] if lc("rviz").lower() == "true" else [])


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("task", default_value="2"),
        DeclareLaunchArgument("speed", default_value=""),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("wait_for_go", default_value="true"),
        DeclareLaunchArgument("settings", default_value=""),
        DeclareLaunchArgument("start_x", default_value="0.0"),
        DeclareLaunchArgument("start_y", default_value="0.2"),
        DeclareLaunchArgument("start_yaw_deg", default_value="0.0"),
        DeclareLaunchArgument("random_start", default_value="false"),
        DeclareLaunchArgument("obstacles", default_value="default"),
        DeclareLaunchArgument("seed", default_value=""),
        DeclareLaunchArgument("camera_hz", default_value="30"),
        DeclareLaunchArgument("backlash", default_value="0.0"),
        DeclareLaunchArgument("steer_lag", default_value="0.0"),
        DeclareLaunchArgument("steer_offset", default_value="0.0"),
        DeclareLaunchArgument("steer_gain", default_value="1.0"),
        DeclareLaunchArgument("camera_delay", default_value="0.0"),
        DeclareLaunchArgument("camera_yaw_err_deg", default_value="0.0"),
        DeclareLaunchArgument("rviz", default_value="false"),
        OpaqueFunction(function=_setup),
    ])
