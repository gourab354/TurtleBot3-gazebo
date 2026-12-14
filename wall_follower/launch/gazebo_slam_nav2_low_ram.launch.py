"""Low-RAM (8 GB) Gazebo + SLAM Toolbox + Nav2 + RViz2 launch for TurtleBot3 (Jazzy)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_dir = get_package_share_directory("wall_follower")
    tb3_gazebo_dir = get_package_share_directory("turtlebot3_gazebo")
    slam_dir = get_package_share_directory("slam_toolbox")
    nav2_dir = get_package_share_directory("nav2_bringup")

    rviz_arg = DeclareLaunchArgument(
        "rviz",
        default_value="true",
        description="Launch RViz2 3D viewer (set rviz:=false to save ~600 MB RAM)",
    )
    x_pose_arg = DeclareLaunchArgument("x_pose", default_value="-2.0")
    y_pose_arg = DeclareLaunchArgument("y_pose", default_value="-0.5")

    use_rviz = LaunchConfiguration("rviz")
    x_pose = LaunchConfiguration("x_pose")
    y_pose = LaunchConfiguration("y_pose")

    # TurtleBot3 Jazzy Gazebo world (gz sim + robot_state_publisher + spawn + bridge)
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_gazebo_dir, "launch", "turtlebot3_world.launch.py")
        ),
        launch_arguments={"x_pose": x_pose, "y_pose": y_pose}.items(),
    )

    # SLAM Toolbox (online_async) with low-RAM config
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_dir, "launch", "online_async_launch.py")
        ),
        launch_arguments={
            "slam_params_file": os.path.join(pkg_dir, "config", "slam_toolbox_low_ram.yaml"),
            "use_sim_time": "true",
        }.items(),
    )

    # Nav2 stack with low-RAM config
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_dir, "launch", "navigation_launch.py")
        ),
        launch_arguments={
            "params_file": os.path.join(pkg_dir, "config", "nav2_low_ram_params.yaml"),
            "use_sim_time": "true",
        }.items(),
    )

    # 3D RViz2
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        parameters=[{"use_sim_time": True}],
        arguments=["-d", os.path.join(nav2_dir, "rviz", "nav2_default_view.rviz")],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription(
        [
            rviz_arg,
            x_pose_arg,
            y_pose_arg,
            gazebo_launch,
            slam_launch,
            nav2_launch,
            rviz_node,
        ]
    )
