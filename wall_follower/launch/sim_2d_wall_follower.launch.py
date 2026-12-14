"""Launch the lightweight 2D simulator alongside wall_follower_node."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    mode_arg = DeclareLaunchArgument("mode", default_value="wall_follow")
    world_arg = DeclareLaunchArgument("world", default_value="turtlebot3_world")
    target_arg = DeclareLaunchArgument("target_distance", default_value="0.5")
    kp_arg = DeclareLaunchArgument("kp", default_value="1.5")

    sim_node = Node(
        package="wall_follower",
        executable="sim_2d_node",
        name="sim_2d_node",
        output="screen",
        parameters=[{"world": LaunchConfiguration("world")}],
    )

    follower_node = Node(
        package="wall_follower",
        executable="wall_follower_node",
        name="wall_follower",
        output="screen",
        parameters=[
            {
                "mode": LaunchConfiguration("mode"),
                "target_distance": LaunchConfiguration("target_distance"),
                "kp": LaunchConfiguration("kp"),
            }
        ],
    )

    return LaunchDescription([mode_arg, world_arg, target_arg, kp_arg, sim_node, follower_node])
