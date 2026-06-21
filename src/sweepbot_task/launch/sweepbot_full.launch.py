import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def include_pkg_launch(package, launch_file, arguments=None, condition=None):
    source = PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory(package), "launch", launch_file)
    )
    kwargs = {"launch_arguments": (arguments or {}).items()}
    if condition is not None:
        kwargs["condition"] = condition
    return IncludeLaunchDescription(source, **kwargs)


def generate_launch_description():
    slam = LaunchConfiguration("slam")
    rviz = LaunchConfiguration("rviz")
    map_yaml = LaunchConfiguration("map")
    autostart = LaunchConfiguration("autostart")
    task_params = PathJoinSubstitution(
        [FindPackageShare("sweepbot_task"), "config", "task.yaml"]
    )
    rviz_config = PathJoinSubstitution(
        [FindPackageShare("sweepbot_task"), "rviz", "sweepbot_view.rviz"]
    )

    return LaunchDescription(
        [
            # Navigation from a saved map is the normal operating mode. Use
            # slam:=true only while creating/updating a map.
            DeclareLaunchArgument("slam", default_value="false"),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("autostart", default_value="false"),
            DeclareLaunchArgument(
                "map",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("sweepbot_localization"), "maps", "home.yaml"]
                ),
            ),
            include_pkg_launch("sweepbot_gazebo", "sweepbot_world.launch.py"),
            include_pkg_launch("sweepbot_localization", "slam.launch.py", condition=IfCondition(slam)),
            include_pkg_launch(
                "sweepbot_localization",
                "static_map.launch.py",
                arguments={"map": map_yaml},
                condition=UnlessCondition(slam),
            ),
            include_pkg_launch("sweepbot_control", "control.launch.py"),
            include_pkg_launch("sweepbot_planner", "planner.launch.py"),
            Node(
                package="sweepbot_task",
                executable="coverage_monitor.py",
                name="coverage_monitor",
                parameters=[task_params, {"use_sim_time": True}],
                output="screen",
            ),
            Node(
                package="sweepbot_task",
                executable="sweep_task_manager.py",
                name="sweep_task_manager",
                parameters=[
                    task_params,
                    {
                        "use_sim_time": True,
                        "autostart": ParameterValue(autostart, value_type=bool),
                    },
                ],
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", rviz_config],
                parameters=[{"use_sim_time": True}],
                condition=IfCondition(rviz),
                output="screen",
            ),
        ]
    )
