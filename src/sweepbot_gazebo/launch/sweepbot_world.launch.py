import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    world = LaunchConfiguration("world")
    x = LaunchConfiguration("x")
    y = LaunchConfiguration("y")
    yaw = LaunchConfiguration("yaw")

    gazebo_pkg = get_package_share_directory("gazebo_ros")
    this_pkg = get_package_share_directory("sweepbot_gazebo")
    model_path = os.path.join(this_pkg, "models")

    xacro_file = PathJoinSubstitution(
        [FindPackageShare("sweepbot_description"), "urdf", "sweepbot.urdf.xacro"]
    )
    robot_description = {
        "robot_description": Command(["xacro ", xacro_file, " use_sim_time:=", use_sim_time])
    }

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument(
                "world",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("sweepbot_gazebo"), "worlds", "home.world"]
                ),
            ),
            DeclareLaunchArgument("x", default_value="-4.05"),
            DeclareLaunchArgument("y", default_value="2.95"),
            DeclareLaunchArgument("yaw", default_value="-1.57"),
            SetEnvironmentVariable("GAZEBO_MODEL_PATH", model_path),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(gazebo_pkg, "launch", "gazebo.launch.py")
                ),
                launch_arguments={
                    "world": world,
                    "verbose": "false",
                    "extra_gazebo_args": "-s libgazebo_ros_init.so -s libgazebo_ros_factory.so",
                }.items(),
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[robot_description, {"use_sim_time": use_sim_time}],
                output="screen",
            ),
            TimerAction(
                period=5.0,
                actions=[
                    Node(
                        package="gazebo_ros",
                        executable="spawn_entity.py",
                        arguments=[
                            "-topic",
                            "robot_description",
                            "-entity",
                            "sweepbot",
                            "-x",
                            x,
                            "-y",
                            y,
                            "-Y",
                            yaw,
                        ],
                        output="screen",
                    )
                ],
            ),
        ]
    )
