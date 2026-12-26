import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    perception = os.path.join(get_package_share_directory("amr_perception"),
                              "launch", "perception.launch.py")
    nodes = [Node(package="amr_control", executable=exe, name=exe, output="screen")
             for exe in ("ultrasonic", "robot_driver", "imu", "encoders", "odometry", "localization")]
    return LaunchDescription([
        DeclareLaunchArgument("perception", default_value="true"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(perception),
                                 condition=IfCondition(LaunchConfiguration("perception"))),
        *nodes,
    ])
