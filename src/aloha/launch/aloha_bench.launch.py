"""Bring up the four arms (two leaders, two followers) for bench teleop and lab demos.

Wraps aloha_bringup.launch.py with the options that fit the stationary bench rig:
no mobile base, no joystick, no cameras, no gravity compensation.

  ros2 launch aloha aloha_bench.launch.py
  ros2 launch aloha aloha_bench.launch.py use_cameras:=true     # override any default
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

BENCH_DEFAULTS = {
    'is_mobile': 'false',
    'use_base': 'false',
    'use_joystick_teleop': 'false',
    'use_cameras': 'false',
    'use_gravity_compensation': 'false',
}


def generate_launch_description():
    declared = [DeclareLaunchArgument(k, default_value=v) for k, v in BENCH_DEFAULTS.items()]
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('aloha'), 'launch', 'aloha_bringup.launch.py'])
        ),
        launch_arguments={k: LaunchConfiguration(k) for k in BENCH_DEFAULTS}.items(),
    )
    return LaunchDescription([*declared, bringup])
