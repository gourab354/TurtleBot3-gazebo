"""Launch TurtleBot3 Gazebo world alongside wall_follower_node."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    mode_arg = DeclareLaunchArgument("mode", default_value="wall_follow")
    stamped_arg = DeclareLaunchArgument("use_stamped_vel", default_value="false")

    tb3_gazebo_dir = get_package_share_directory("turtlebot3_gazebo")
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_gazebo_dir, "launch", "turtlebot3_world.launch.py")
        )
    )

    follower_node = Node(
        package="wall_follower",
        executable="wall_follower_node",
        name="wall_follower",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "mode": LaunchConfiguration("mode"),
                "use_stamped_vel": LaunchConfiguration("use_stamped_vel"),
            }
        ],
    )

    return LaunchDescription([mode_arg, stamped_arg, gazebo_launch, follower_node])
