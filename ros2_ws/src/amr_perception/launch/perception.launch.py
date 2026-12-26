import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("amr_perception"), "config", "lane_detector.yaml")
    lc = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("start_camera", default_value="true"),
        DeclareLaunchArgument("config", default_value=cfg),
        DeclareLaunchArgument("n_lanes", default_value="2"),
        DeclareLaunchArgument("start_lane", default_value="0"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("width", default_value="640"),
        DeclareLaunchArgument("height", default_value="480"),
        DeclareLaunchArgument("sensor_mode", default_value="1296:972"),
        DeclareLaunchArgument("frame_us", default_value="66666"),
        DeclareLaunchArgument("cam_x", default_value="0.238"),
        DeclareLaunchArgument("cam_z", default_value="0.128"),
        DeclareLaunchArgument("cam_pitch", default_value="0.07"),

        Node(package="camera_ros", executable="camera_node", name="camera",
             condition=IfCondition(lc("start_camera")),
             parameters=[{"camera": 0, "format": "RGB888",
                          "width": ParameterValue(lc("width"), value_type=int),
                          "height": ParameterValue(lc("height"), value_type=int),
                          "sensor_mode": lc("sensor_mode"),
                          "FrameDurationLimits": ParameterValue(["[", lc("frame_us"), ",", lc("frame_us"), "]"])}]),

        Node(package="tf2_ros", executable="static_transform_publisher", name="camera_tf",
             arguments=["--x", lc("cam_x"), "--y", "0", "--z", lc("cam_z"),
                        "--roll", "0", "--pitch", lc("cam_pitch"), "--yaw", "0",
                        "--frame-id", "base_link", "--child-frame-id", "camera_link"]),

        Node(package="tf2_ros", executable="static_transform_publisher", name="ultrasonic_tf",
             arguments=["--x", "0.28", "--z", "0.05", "--frame-id", "base_link",
                        "--child-frame-id", "ultrasonic_link"]),

        Node(package="amr_perception", executable="lane_detector", name="lane_detector",
             parameters=[lc("config"),
                         {"n_lanes": ParameterValue(lc("n_lanes"), value_type=int),
                          "start_lane": ParameterValue(lc("start_lane"), value_type=int),
                          "use_sim_time": ParameterValue(lc("use_sim_time"), value_type=bool)}],
             output="screen"),
    ])
