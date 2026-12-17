from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution([FindPackageShare('evacuation_robot'), 'config', 'mission.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='evacuation_robot', executable='mission', output='screen',
             parameters=[params, {'use_sim_time': LaunchConfiguration('use_sim_time')}]),
    ])
