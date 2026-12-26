from glob import glob

from setuptools import setup

package_name = "amr_sim"
setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/worlds", glob("worlds/*.sdf") + ["worlds/make_worlds.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": [
        "sim_hardware = amr_sim.sim_hardware:main",
        "sim_monitor = amr_sim.sim_monitor:main",
        "sim_tool = amr_sim.sim_tool:main",
        "camera_delay = amr_sim.camera_delay:main",
    ]},
)
