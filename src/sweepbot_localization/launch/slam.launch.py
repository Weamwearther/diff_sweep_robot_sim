from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    slam_params = PathJoinSubstitution(
        [FindPackageShare("sweepbot_localization"), "config", "slam_toolbox.yaml"]
    )
    ekf_params = PathJoinSubstitution(
        [FindPackageShare("sweepbot_localization"), "config", "ekf.yaml"]
    )
    return LaunchDescription(
        [
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_filter_node",
                parameters=[ekf_params],
                output="screen",
            ),
            Node(
                package="slam_toolbox",
                executable="async_slam_toolbox_node",
                name="slam_toolbox",
                parameters=[slam_params],
                output="screen",
            ),
        ]
    )
