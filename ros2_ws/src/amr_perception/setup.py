from glob import glob

from setuptools import setup

package_name = "amr_perception"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="MCT443s team",
    maintainer_email="todo@todo.com",
    description="Camera lane detection with RViz visualization",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "lane_detector = amr_perception.lane_detector:main",
            "ipm_calibrator = amr_perception.ipm_calibrator:main",
        ],
    },
)
