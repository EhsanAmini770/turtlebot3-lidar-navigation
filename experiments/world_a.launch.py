from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter, SetRemap


def generate_launch_description():
    simulation = Path(get_package_share_directory("turtlebot3_custom_simulation"))
    navigation = Path(get_package_share_directory("navigation_pkg"))
    return LaunchDescription([
        DeclareLaunchArgument("x_pose", default_value="0.0"),
        DeclareLaunchArgument("y_pose", default_value="0.0"),
        DeclareLaunchArgument("odom_topic", default_value="/wheel_odom"),
        DeclareLaunchArgument(
            "config_path", default_value=str(Path(__file__).with_name("world_a_config.py")),
        ),
        SetParameter(name="use_sim_time", value=True),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(simulation / "launch/team_world_a.launch.py")),
            launch_arguments={
                "gui": "false",
                "x_pose": LaunchConfiguration("x_pose"),
                "y_pose": LaunchConfiguration("y_pose"),
                "seed": "42",
            }.items(),
        ),
        GroupAction([
            SetRemap(src="/wheel_odom", dst=LaunchConfiguration("odom_topic")),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(navigation / "launch/navigation.launch.py")),
                launch_arguments={
                    "rviz": "false",
                    "map_path": str(navigation / "maps/team_world_a.pkl"),
                    "config_path": LaunchConfiguration("config_path"),
                }.items(),
            ),
        ]),
    ])
