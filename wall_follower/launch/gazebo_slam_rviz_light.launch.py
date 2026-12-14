"""Lightweight Gazebo Sim + 3D SLAM Mapping + Obstacle-Avoiding A->B Navigation.

Runs smoothly on 8 GB RAM (no heavy Nav2 stack):
  1. Gazebo Sim (TurtleBot3 World)
  2. slam_toolbox (online_async /map)
  3. mapper_3d_node (builds 3D extruded walls & floor in RViz2)
  4. navigator_node (auto-explores & avoids obstacles; click '2D Goal Pose'
     or 'Publish Point' in RViz2 to navigate A -> B along an A* path)
  5. RViz2 (3D RobotModel + LaserScan + 3D Map + Planned Path + Goal Tool)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_dir = get_package_share_directory("wall_follower")
    tb3_gazebo_dir = get_package_share_directory("turtlebot3_gazebo")
    slam_dir = get_package_share_directory("slam_toolbox")

    auto_explore_arg = DeclareLaunchArgument("auto_explore", default_value="true")
    waypoint_mode_arg = DeclareLaunchArgument("waypoint_mode", default_value="false")
    stamped_arg = DeclareLaunchArgument("use_stamped_vel", default_value="false")
    x_pose_arg = DeclareLaunchArgument("x_pose", default_value="-2.0")
    y_pose_arg = DeclareLaunchArgument("y_pose", default_value="-0.5")

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_gazebo_dir, "launch", "turtlebot3_world.launch.py")
        ),
        launch_arguments={
            "x_pose": LaunchConfiguration("x_pose"),
            "y_pose": LaunchConfiguration("y_pose"),
        }.items(),
    )

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_dir, "launch", "online_async_launch.py")
        ),
        launch_arguments={
            "slam_params_file": os.path.join(pkg_dir, "config", "slam_toolbox_low_ram.yaml"),
            "use_sim_time": "true",
        }.items(),
    )

    mapper_3d_node = Node(
        package="wall_follower",
        executable="mapper_3d_node",
        name="mapper_3d_node",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    navigator_node = Node(
        package="wall_follower",
        executable="navigator_node",
        name="navigator_node",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "auto_explore": LaunchConfiguration("auto_explore"),
                "waypoint_mode": LaunchConfiguration("waypoint_mode"),
                "use_stamped_vel": LaunchConfiguration("use_stamped_vel"),
            }
        ],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        parameters=[{"use_sim_time": True}],
        arguments=["-d", os.path.join(pkg_dir, "config", "turtlebot3_slam.rviz")],
    )

    return LaunchDescription(
        [
            SetEnvironmentVariable("TURTLEBOT3_MODEL", "burger"),
            AppendEnvironmentVariable(
                "GZ_SIM_RESOURCE_PATH",
                os.path.join(tb3_gazebo_dir, "models"),
            ),
            auto_explore_arg,
            waypoint_mode_arg,
            stamped_arg,
            x_pose_arg,
            y_pose_arg,
            gazebo_launch,
            slam_launch,
            mapper_3d_node,
            navigator_node,
            rviz_node,
        ]
    )
