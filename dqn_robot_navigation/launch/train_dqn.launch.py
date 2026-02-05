import launch
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    algorithm = LaunchConfiguration('algorithm', default='DQN')
    pkg_name = 'stage_ros2'
    inclide_launch_file = PathJoinSubstitution([
        FindPackageShare(pkg_name),
        'launch',
        'demo.launch.py',
    ])
    stage_ros2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            inclide_launch_file
        ),
        launch_arguments={
            'world': 'cave',
            'use_stamped_velocity': 'false',
        }.items(),
    )

    return launch.LaunchDescription([
        stage_ros2_launch,
        Node(
            package='dqn_robot_navigation',
            executable='odom_resetter',
            name='odom_resetter',
            output='screen',
        ),
        TimerAction(
            period=2.,
            actions=[Node(
                package='dqn_robot_navigation',
                executable='train_node',
                name='train_node',
                output='screen',
                arguments=[algorithm],
            )],
        ),
    ])
