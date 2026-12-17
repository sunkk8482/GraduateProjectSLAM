from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution([FindPackageShare('evacuation_robot'), 'config', 'mission.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('enable_microphone', default_value='false'),
        DeclareLaunchArgument('enable_voice', default_value='true'),
        DeclareLaunchArgument('enable_gpio', default_value='false'),
        Node(package='evacuation_robot', executable='mission', output='screen',
             parameters=[params, {'use_sim_time': LaunchConfiguration('use_sim_time')}]),
        Node(package='evacuation_robot', executable='alarm_audio', output='screen',
             condition=IfCondition(LaunchConfiguration('enable_microphone')), parameters=[params]),
        Node(package='evacuation_robot', executable='voice', output='screen',
             condition=IfCondition(LaunchConfiguration('enable_voice'))),
        Node(package='evacuation_robot', executable='gpio_button', output='screen',
             condition=IfCondition(LaunchConfiguration('enable_gpio')), parameters=[params]),
    ])
