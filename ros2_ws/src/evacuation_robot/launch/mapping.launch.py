from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mapping = PathJoinSubstitution([FindPackageShare('slam_toolbox'), 'launch', 'online_async_launch.py'])
    return LaunchDescription([IncludeLaunchDescription(PythonLaunchDescriptionSource(mapping),
                              launch_arguments={'use_sim_time': 'true'}.items())])
