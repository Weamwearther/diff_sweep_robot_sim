from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    map_yaml = LaunchConfiguration("map")
    initial_x = LaunchConfiguration("initial_x")
    initial_y = LaunchConfiguration("initial_y")
    initial_yaw = LaunchConfiguration("initial_yaw")
    ekf_params = PathJoinSubstitution(
        [FindPackageShare("sweepbot_localization"), "config", "ekf.yaml"]
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "map",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("sweepbot_localization"), "maps", "home.yaml"]
                ),
            ),
            DeclareLaunchArgument("initial_x", default_value="-4.05"),
            DeclareLaunchArgument("initial_y", default_value="2.95"),
            DeclareLaunchArgument("initial_yaw", default_value="-1.57"),
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_filter_node",
                parameters=[ekf_params],
                output="screen",
            ),
            Node(
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                parameters=[{"use_sim_time": True, "yaml_filename": map_yaml}],
                output="screen",
            ),
            Node(
                package="nav2_amcl",
                executable="amcl",
                name="amcl",
                parameters=[
                    PathJoinSubstitution(
                        [FindPackageShare("sweepbot_localization"), "config", "map_server.yaml"]
                    ),
                    {
                        "set_initial_pose": True,
                        "initial_pose.x": ParameterValue(initial_x, value_type=float),
                        "initial_pose.y": ParameterValue(initial_y, value_type=float),
                        "initial_pose.yaw": ParameterValue(initial_yaw, value_type=float),
                    },
                ],
                output="screen",
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_localization",
                parameters=[
                    {
                        "use_sim_time": True,
                        "autostart": True,
                        "node_names": ["map_server", "amcl"],
                    }
                ],
                output="screen",
            ),
        ]
    )
