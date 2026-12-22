"""Launch the navigation stack and its safety gate."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    package_share = get_package_share_directory('navigation_pkg')
    default_config = PathJoinSubstitution([package_share, 'config', 'navigation_config.py'])
    default_rviz = PathJoinSubstitution([package_share, 'rviz', 'navigation_pkg.rviz'])
    sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='true')
    clock = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}

    config_arg = DeclareLaunchArgument(
        'config_path',
        default_value=default_config,
        description='Path to navigation_config.py',
    )

    map_arg = DeclareLaunchArgument(
        'map_path',
        default_value='',
        description='Path to a saved map. Defaults to the map path in the navigation config.',
    )

    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Whether to launch RViz2 for navigation visualization',
    )

    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value=default_rviz,
        description='RViz configuration file',
    )

    profile_nav_arg = DeclareLaunchArgument(
        'profile_navigation',
        default_value='false',
        description='Run navigation_node under cProfile',
    )

    map_loader_node = Node(
        package='navigation_pkg',
        executable='static_map_loader',
        name='static_map_loader',
        output='screen',
        parameters=[{
            **clock,
            'config_path': LaunchConfiguration('config_path'),
            'map_path': ParameterValue(LaunchConfiguration('map_path'), value_type=str),
        }],
        on_exit=[Shutdown(reason='Static map loader exited')],
    )

    safety_gate_node = Node(
        package='navigation_pkg',
        executable='safety_gate',
        name='safety_gate',
        output='screen',
        parameters=[{**clock, 'config_path': LaunchConfiguration('config_path')}],
        on_exit=[Shutdown(reason='Safety gate exited')],
    )

    navigation_node = Node(
        package='navigation_pkg',
        executable='navigation_node',
        name='navigation_node',
        output='screen',
        parameters=[{**clock, 'config_path': LaunchConfiguration('config_path')}],
        condition=UnlessCondition(LaunchConfiguration('profile_navigation')),
    )

    profiled_navigation_node = Node(
        package='navigation_pkg',
        executable='navigation_node',
        name='navigation_node',
        output='screen',
        parameters=[{**clock, 'config_path': LaunchConfiguration('config_path')}],
        prefix='/usr/bin/env python3 -m cProfile -o /tmp/navigation_node.prof',
        condition=IfCondition(LaunchConfiguration('profile_navigation')),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='navigation_rviz',
        output='screen',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[clock],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription([
        sim_time_arg,
        config_arg,
        map_arg,
        rviz_arg,
        rviz_config_arg,
        profile_nav_arg,
        map_loader_node,
        safety_gate_node,
        navigation_node,
        profiled_navigation_node,
        rviz_node,
    ])
