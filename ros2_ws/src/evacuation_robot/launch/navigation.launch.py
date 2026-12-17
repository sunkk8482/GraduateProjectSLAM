"""Launch standard Nav2 with a saved map, plus the project mission."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    nav = PathJoinSubstitution([FindPackageShare('nav2_bringup'), 'launch', 'bringup_launch.py'])
    mission = PathJoinSubstitution([FindPackageShare('evacuation_robot'), 'launch', 'mission.launch.py'])
    params = PathJoinSubstitution([FindPackageShare('evacuation_robot'), 'config', 'nav2.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Absolute path to a ROS map YAML file'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('enable_microphone', default_value='false'),
        DeclareLaunchArgument('enable_voice', default_value='true'),
        DeclareLaunchArgument('enable_gpio', default_value='false'),
        DeclareLaunchArgument('params_file', default_value=params),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(nav), launch_arguments={
            'map': LaunchConfiguration('map'), 'use_sim_time': LaunchConfiguration('use_sim_time'),
            'params_file': LaunchConfiguration('params_file')}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(mission), launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'enable_microphone': LaunchConfiguration('enable_microphone'),
            'enable_voice': LaunchConfiguration('enable_voice'),
            'enable_gpio': LaunchConfiguration('enable_gpio')}.items()),
    ])
