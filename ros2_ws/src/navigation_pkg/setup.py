import os
from glob import glob
from setuptools import find_packages, setup

package_name = "navigation_pkg"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/navigation_config.py"]),
        ("share/" + package_name + "/launch", ["launch/navigation.launch.py"]),
        ("share/" + package_name + "/rviz", ["rviz/navigation_pkg.rviz"]),
        (os.path.join("share", package_name, "maps"), glob("maps/*")),
    ],
    install_requires=["setuptools", "slam_utils"],
    zip_safe=True,
    maintainer="Robot Navigation team",
    maintainer_email="robot-navigation@example.org",
    description="TODO: Package description",
    license="TODO: License declaration",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "navigation_node = navigation_pkg.navigation_node:main",
            "safety_gate = navigation_pkg.safety_gate:main",
            "static_map_loader = navigation_pkg.map_loader:main",
        ],
    },
)
