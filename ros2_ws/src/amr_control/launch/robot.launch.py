import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

HARDWARE = [("ultrasonic", "ultrasonic"), ("robot_driver", "robot_driver"),
            ("imu", "imu"), ("encoders", "encoders")]
SOFTWARE = [("drive_controller", "drive_controller"), ("odometry", "odometry"),
            ("localization", "localization")]


def generate_launch_description():
    lc = LaunchConfiguration
    perception = os.path.join(get_package_share_directory("amr_perception"),
                              "launch", "perception.launch.py")
    sim_time = {"use_sim_time": ParameterValue(lc("use_sim_time"), value_type=bool)}
    hw = [Node(package="amr_control", executable=exe, name=name, output="screen",
               condition=IfCondition(lc("hardware")))
          for exe, name in HARDWARE]
    sw = [Node(package="amr_control", executable=exe, name=name, output="screen",
               parameters=[sim_time], condition=IfCondition(lc(f"start_{name}")))
          for exe, name in SOFTWARE]
    return LaunchDescription([
        DeclareLaunchArgument("perception", default_value="true"),
        DeclareLaunchArgument("hardware", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("start_drive_controller", default_value="true"),
        DeclareLaunchArgument("start_odometry", default_value="true"),
        DeclareLaunchArgument("start_localization", default_value="true"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(perception),
                                 launch_arguments={"start_camera": lc("hardware")}.items(),
                                 condition=IfCondition(lc("perception"))),
        *hw, *sw,
    ])
