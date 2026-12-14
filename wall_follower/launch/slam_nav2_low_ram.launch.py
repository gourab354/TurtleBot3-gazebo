"""Launch lightweight sim_odom_tf_node + slam_toolbox + Nav2 + 3D RViz2."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_dir = get_package_share_directory("wall_follower")
    slam_dir = get_package_share_directory("slam_toolbox")
    nav2_dir = get_package_share_directory("nav2_bringup")

    world_arg = DeclareLaunchArgument("world", default_value="turtlebot3_world")

    sim_node = Node(
        package="wall_follower",
        executable="sim_odom_tf_node",
        name="sim_odom_tf_node",
        output="screen",
        parameters=[{"world": LaunchConfiguration("world")}],
    )

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_dir, "launch", "online_async_launch.py")
        ),
        launch_arguments={
            "slam_params_file": os.path.join(pkg_dir, "config", "slam_toolbox_low_ram.yaml"),
            "use_sim_time": "false",
        }.items(),
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_dir, "launch", "navigation_launch.py")
        ),
        launch_arguments={
            "params_file": os.path.join(pkg_dir, "config", "nav2_low_ram_params.yaml"),
            "use_sim_time": "false",
        }.items(),
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", os.path.join(nav2_dir, "rviz", "nav2_default_view.rviz")],
    )

    return LaunchDescription([world_arg, sim_node, slam_launch, nav2_launch, rviz_node])
