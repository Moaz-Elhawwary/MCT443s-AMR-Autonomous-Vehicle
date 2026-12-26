import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

TASK_SETTINGS = "TASK_MODE='task1';LANE_CHANGES_ENABLED=False;STOP_DISTANCE_M=10.0;WAIT_FOR_GO=True"
N_LANES = "1"


def _env(context):
    speed = LaunchConfiguration("speed").perform(context)
    parts = [TASK_SETTINGS]
    if speed:
        parts.append(f"FULL_SPEED={float(speed)}")
    parts.append(LaunchConfiguration("extra_settings").perform(context))
    parts.append(os.environ.get("AMR_SETTINGS", ""))
    return [SetEnvironmentVariable("AMR_SETTINGS", ";".join(p for p in parts if p))]


def generate_launch_description():
    lc = LaunchConfiguration
    robot = os.path.join(get_package_share_directory("amr_control"), "launch", "robot.launch.py")
    return LaunchDescription([
        DeclareLaunchArgument("speed", default_value=""),
        DeclareLaunchArgument("extra_settings", default_value=""),
        DeclareLaunchArgument("hardware", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("n_lanes", default_value=N_LANES),
        DeclareLaunchArgument("start_lane", default_value="0"),
        OpaqueFunction(function=_env),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(robot),
                                 launch_arguments={"hardware": lc("hardware"),
                                                   "use_sim_time": lc("use_sim_time"),
                                                   "n_lanes": lc("n_lanes"),
                                                   "start_lane": lc("start_lane")}.items()),
    ])
