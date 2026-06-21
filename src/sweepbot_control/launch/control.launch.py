from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution(
        [FindPackageShare("sweepbot_control"), "config", "cmd_vel_smoother.yaml"]
    )
    return LaunchDescription(
        [
            Node(
                package="sweepbot_control",
                executable="cmd_vel_smoother.py",
                name="cmd_vel_smoother",
                parameters=[params, {"use_sim_time": True}],
                output="screen",
            )
        ]
    )
