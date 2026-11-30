import os
from glob import glob

from setuptools import setup

package_name = "tiago_control_node"

setup(
    name=package_name,
    version="0.5.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    # Makes `colcon test` use pytest; without it colcon falls back to unittest and
    # silently runs 0 of our (pytest-style) tests. tests_require for the older
    # setuptools in the Docker image, extras_require["test"] for newer ones (pixi).
    tests_require=["pytest"],
    extras_require={"test": ["pytest"]},
    zip_safe=True,
    maintainer="Dionis Totsila",
    maintainer_email="dionis.totsila@inria.fr",
    description="Tiago OpenSoT Control Node",
    license="BSD-3-Clause",
    entry_points={
        "console_scripts": [
            # one whole-body controller for every robot in config/robots.yaml
            "wbc_node = tiago_control_node.wbc_node:main",
            # kept names: same node, robot fixed
            "tiago_pro_opensot_node = tiago_control_node.wbc_node:main_pro",
            "tiago_opensot_node = tiago_control_node.wbc_node:main_dual",
            "cartesian_interface_node = tiago_control_node.cartesian_interface_node:main",
            "dummy_obstacles = tiago_control_node.dummy_obstacles:main",
            # robot side: WBC output -> ros2_control controllers (runs on the robot)
            "ros_control_bridge = tiago_control_node.ros_control_bridge:main",
            # stand-in for the robot's controllers (sim_robot.launch.py)
            "fake_robot = tiago_control_node.fake_robot:main",
        ],
    },
)
