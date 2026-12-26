from glob import glob
from setuptools import setup

package_name = "amr_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="MCT443s team",
    maintainer_email="todo@todo.com",
    description="AMR control nodes",
    license="MIT",
    entry_points={
        "console_scripts": [
            "ultrasonic = amr_control.ultrasonic_node:main",
            "drive_controller = amr_control.drive_controller:main",
            "robot_driver = amr_control.robot_driver:main",
            "imu = amr_control.imu_node:main",
            "calibrate_imu = amr_control.calibrate_imu:main",
            "servo_test = amr_control.servo_test:main",
            "steer_test = amr_control.steer_test:main",
            "panel_bridge = amr_control.panel_bridge:main",
            "encoders = amr_control.encoder_node:main",
            "odometry = amr_control.odometry_node:main",
            "localization = amr_control.localization_node:main",
            "teleop = amr_control.teleop:main",
        ],
    },
)
