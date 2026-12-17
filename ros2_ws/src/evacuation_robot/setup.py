from glob import glob
from setuptools import setup

package_name = 'evacuation_robot'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/urdf', glob('urdf/*.xacro')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/sounds', glob('sounds/*.wav')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Project maintainer',
    maintainer_email='maintainer@example.com',
    description='Fire evacuation robot mission and simulation bringup',
    license='TODO',
    entry_points={'console_scripts': [
        'mission = evacuation_robot.mission:main',
        'alarm_audio = evacuation_robot.alarm_audio:main',
        'voice = evacuation_robot.voice:main',
        'gpio_button = evacuation_robot.gpio_button:main',
    ]},
)
