"""Bring up one delivery depot trial from the repository checkout."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

import yaml

SCENARIOS = yaml.safe_load(Path(__file__).with_name("delivery_depot_scenarios.yaml").read_text())


def start_scenario(context):
    scenario = LaunchConfiguration("scenario").perform(context)
    x, y = map(str, SCENARIOS[scenario]["start"])
    experiments = Path(__file__).resolve().parent
    simulation = Path(get_package_share_directory("turtlebot3_custom_simulation"))
    navigation = Path(get_package_share_directory("navigation_pkg"))
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(simulation / "launch/simulation.launch.py")),
            launch_arguments={
                "world": LaunchConfiguration("world"),
                "gui": LaunchConfiguration("gui"),
                "x_pose": x,
                "y_pose": y,
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(navigation / "launch/navigation.launch.py")),
            launch_arguments={
                "map_path": LaunchConfiguration("map_path"),
                "config_path": str(experiments / SCENARIOS[scenario]["config"]),
                "rviz": LaunchConfiguration("rviz"),
                "rviz_config": str(experiments / "delivery_depot.rviz"),
            }.items(),
        ),
    ]


def generate_launch_description():
    source = Path(__file__).resolve().parents[1] / "ros2_ws/src"
    world = source / "turtlebot3_custom_simulation/worlds/delivery_depot.world"
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="A", choices=list(SCENARIOS)),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("world", default_value=str(world)),
        DeclareLaunchArgument(
            "map_path", default_value=str(source / "navigation_pkg/maps/delivery_depot.pkl"),
        ),
        OpaqueFunction(function=start_scenario),
    ])
