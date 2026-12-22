import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_share = get_package_share_directory('mapping_pkg')
    rviz_config_file = LaunchConfiguration(
        'rviz_config', default=os.path.join(pkg_share, 'rviz', 'mapping_pkg.rviz'),
    )
    clock = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    config = {**clock, 'config_path': LaunchConfiguration('config_path')}

    delta_publisher = Node(
        package='mapping_pkg',
        executable='delta_publisher',
        name='delta_publisher',
        output='screen',
        parameters=[{**clock, 'odom_topic': LaunchConfiguration('odom_topic')}],
    )

    grid_fastslam = Node(
        package='mapping_pkg',
        executable='grid_fastslam',
        name='GridFastSLAMNode',
        output='screen',
        parameters=[config],
    )

    map_dump = Node(
        package='mapping_pkg',
        executable='map_dump',
        name='map_dump',
        output='screen',
        parameters=[config],
    )

    safety_gate = Node(
        package='navigation_pkg',
        executable='safety_gate',
        name='safety_gate',
        output='screen',
        parameters=[{
            **clock,
            'mode': 'manual_mapping',
            'manual_source': LaunchConfiguration('manual_source'),
        }],
    )

    start_rviz2_cmd = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
        parameters=[clock],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    ld = LaunchDescription()
    ld.add_action(DeclareLaunchArgument('use_sim_time', default_value='true'))
    ld.add_action(DeclareLaunchArgument('odom_topic', default_value='/calc_odom'))
    ld.add_action(DeclareLaunchArgument('manual_source', default_value='mapping_teleop'))
    ld.add_action(DeclareLaunchArgument(
        'config_path', default_value=os.path.join(pkg_share, 'config', 'config.py'),
    ))
    ld.add_action(DeclareLaunchArgument(
        'rviz', default_value='true', description='Start RViz for mapping',
    ))

    # Add delta publisher (converts odometry to deltas)
    ld.add_action(delta_publisher)

    # Add FastSLAM node
    ld.add_action(grid_fastslam)

    # Periodically dump the map to disk
    ld.add_action(map_dump)
    ld.add_action(safety_gate)

    # Add RViz
    ld.add_action(start_rviz2_cmd)

    return ld
