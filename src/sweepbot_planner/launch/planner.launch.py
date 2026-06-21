from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution(
        [FindPackageShare("sweepbot_planner"), "config", "planner.yaml"]
    )
    return LaunchDescription(
        [
            Node(
                package="sweepbot_planner",
                executable="coverage_planner.py",
                name="coverage_planner",
                parameters=[params, {"use_sim_time": True}],
                output="screen",
            ),
            Node(
                package="sweepbot_planner",
                executable="local_path_tracker.py",
                name="local_path_tracker",
                parameters=[params, {"use_sim_time": True}],
                output="screen",
            ),
        ]
    )
