import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    map_yaml = LaunchConfiguration("map")
    autostart = LaunchConfiguration("autostart")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "map",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("sweepbot_localization"), "maps", "home.yaml"]
                ),
            ),
            DeclareLaunchArgument("autostart", default_value="false"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory("sweepbot_task"),
                        "launch",
                        "sweepbot_full.launch.py",
                    )
                ),
                launch_arguments={
                    "slam": "false",
                    "map": map_yaml,
                    "autostart": autostart,
                }.items(),
            ),
        ]
    )
