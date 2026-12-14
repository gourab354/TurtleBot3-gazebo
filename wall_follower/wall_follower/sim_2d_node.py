"""Lightweight ROS 2 2D LIDAR simulator node (replaces Gazebo on 8 GB RAM)."""

import math

from geometry_msgs.msg import Twist, TwistStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from wall_follower.controller_logic import MAX_VALID_RANGE, MIN_VALID_RANGE
from wall_follower.sim_2d_world import World2D


class Sim2DNode(Node):
    """Publishes 360-deg LaserScan on /scan and integrates /cmd_vel in 2D."""

    def __init__(self) -> None:
        super().__init__("sim_2d_node")

        self.declare_parameter("world", "turtlebot3_world")
        self.declare_parameter("use_stamped_vel", False)
        self.declare_parameter("rate_hz", 20.0)

        world_name = str(self.get_parameter("world").value)
        use_stamped = bool(self.get_parameter("use_stamped_vel").value)
        rate_hz = float(self.get_parameter("rate_hz").value)

        self.world = World2D.preset(world_name)
        self.dt = 1.0 / max(1.0, rate_hz)
        self.cmd_linear_x = 0.0
        self.cmd_angular_z = 0.0

        self.scan_pub = self.create_publisher(
            LaserScan, "/scan", qos_profile_sensor_data
        )
        if use_stamped:
            self.create_subscription(TwistStamped, "/cmd_vel", self._on_cmd_stamped, 10)
        else:
            self.create_subscription(Twist, "/cmd_vel", self._on_cmd, 10)

        self.timer = self.create_timer(self.dt, self._on_timer)
        self.get_logger().info(
            f"sim_2d_node running (world={world_name}, rate={rate_hz:.1f} Hz)"
        )

    def _on_cmd(self, msg: Twist) -> None:
        self.cmd_linear_x = float(msg.linear.x)
        self.cmd_angular_z = float(msg.angular.z)

    def _on_cmd_stamped(self, msg: TwistStamped) -> None:
        self.cmd_linear_x = float(msg.twist.linear.x)
        self.cmd_angular_z = float(msg.twist.angular.z)

    def _on_timer(self) -> None:
        self.world.step_physics(self.cmd_linear_x, self.cmd_angular_z, self.dt)
        ranges = self.world.scan(360)

        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = "base_scan"
        scan.angle_min = 0.0
        scan.angle_max = 2.0 * math.pi * (359.0 / 360.0)
        scan.angle_increment = (2.0 * math.pi) / 360.0
        scan.time_increment = 0.0
        scan.scan_time = self.dt
        scan.range_min = MIN_VALID_RANGE
        scan.range_max = MAX_VALID_RANGE
        scan.ranges = ranges
        self.scan_pub.publish(scan)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Sim2DNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
