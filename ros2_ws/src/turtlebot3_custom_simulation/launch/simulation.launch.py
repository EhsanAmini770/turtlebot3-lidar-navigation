import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    if os.environ.setdefault('TURTLEBOT3_MODEL', 'burger') != 'burger':
        raise RuntimeError('The team drive and footprint are configured for TurtleBot3 Burger')

    turtlebot3_share = get_package_share_directory('turtlebot3_gazebo')
    launch_file_dir = os.path.join(turtlebot3_share, 'launch')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    yaw = LaunchConfiguration('yaw')

    pkg_share = get_package_share_directory('turtlebot3_custom_simulation')
    model_paths = [
        os.path.join(pkg_share, 'worlds'),
        os.path.join(turtlebot3_share, 'models'),
        os.environ.get('GAZEBO_MODEL_PATH', ''),
    ]
    os.environ['GAZEBO_MODEL_PATH'] = os.pathsep.join(filter(None, model_paths))

    use_sim_time = LaunchConfiguration('use_sim_time')

    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    gzserver_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={'world': LaunchConfiguration('world')}.items()
    )

    gzclient_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py')
        ),
        condition=IfCondition(LaunchConfiguration('gui')),
    )

    spawn_turtlebot_cmd = Node(
        package='turtlebot3_custom_simulation',
        executable='spawn_team_burger.py',
        arguments=['--x', x_pose, '--y', y_pose, '--yaw', yaw],
        output='screen',
    )

    robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_file_dir, 'robot_state_publisher.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', description='Absolute path to the SDF world file'),
        DeclareLaunchArgument('gui', default_value='true', description='Start the Gazebo GUI'),
        DeclareLaunchArgument('x_pose', default_value='0.0', description='Robot spawn x in meters'),
        DeclareLaunchArgument('y_pose', default_value='0.0', description='Robot spawn y in meters'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Robot spawn yaw in radians'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        gzserver_cmd,
        gzclient_cmd,
        spawn_turtlebot_cmd,
        robot_state_publisher_cmd,
        # Static transform between map and odom
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_tf_pub_map_to_odom',
            arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
            output='screen'
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_tf_pub_map_to_calc_odom',
            arguments=[
                '--x', x_pose, '--y', y_pose, '--yaw', yaw,
                '--frame-id', 'map', '--child-frame-id', 'calc_odom',
            ],
            output='screen'
        ),
        Node(
            package='turtlebot3_custom_simulation',
            executable='turtlebot3_custom_simulation',
            name='turtlebot3_custom_simulation',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'odom_frame': 'calc_odom',
                'base_frame': 'calc_base_footprint',
                "joint_states_frame": "base_footprint",
                'wheels.separation': 0.160,
                'wheels.radius': 0.033,
            }]
        )
    ])
