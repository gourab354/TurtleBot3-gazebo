"""Lightweight ROS 2 2D+TF simulator for real slam_toolbox + Nav2 + 3D RViz2.

Publishes /scan, /odom, and TF (odom -> base_footprint -> base_link -> base_scan)
so you can run the full ROS 2 SLAM + Nav2 stack in 3D RViz2 on 8 GB RAM without Gazebo.
"""

import math

from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from wall_follower.controller_logic import MAX_VALID_RANGE, MIN_VALID_RANGE
from wall_follower.sim_2d_world import World2D


class SimOdomTfNode(Node):
    """Simulates TurtleBot3 kinematics, LIDAR /scan, /odom, and TF frames."""

    def __init__(self) -> None:
        super().__init__("sim_odom_tf_node")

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

        self.scan_pub = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self._publish_static_frames()

        if use_stamped:
            self.create_subscription(TwistStamped, "/cmd_vel", self._on_cmd_stamped, 10)
        else:
            self.create_subscription(Twist, "/cmd_vel", self._on_cmd, 10)

        self.timer = self.create_timer(self.dt, self._on_timer)
        self.get_logger().info(f"sim_odom_tf_node active (world={world_name}, {rate_hz:.0f} Hz)")

    def _publish_static_frames(self) -> None:
        now = self.get_clock().now().to_msg()
        tf_base = TransformStamped()
        tf_base.header.stamp = now
        tf_base.header.frame_id = "base_footprint"
        tf_base.child_frame_id = "base_link"
        tf_base.transform.translation.z = 0.01
        tf_base.transform.rotation.w = 1.0

        tf_scan = TransformStamped()
        tf_scan.header.stamp = now
        tf_scan.header.frame_id = "base_link"
        tf_scan.child_frame_id = "base_scan"
        tf_scan.transform.translation.x = -0.032
        tf_scan.transform.translation.z = 0.172
        tf_scan.transform.rotation.w = 1.0

        self.static_tf.sendTransform([tf_base, tf_scan])

    def _on_cmd(self, msg: Twist) -> None:
        self.cmd_linear_x = float(msg.linear.x)
        self.cmd_angular_z = float(msg.angular.z)

    def _on_cmd_stamped(self, msg: TwistStamped) -> None:
        self.cmd_linear_x = float(msg.twist.linear.x)
        self.cmd_angular_z = float(msg.twist.angular.z)

    def _on_timer(self) -> None:
        self.world.step_physics(self.cmd_linear_x, self.cmd_angular_z, self.dt)
        now = self.get_clock().now().to_msg()

        qz = math.sin(self.world.theta * 0.5)
        qw = math.cos(self.world.theta * 0.5)

        # 1. TF: odom -> base_footprint
        tf_odom = TransformStamped()
        tf_odom.header.stamp = now
        tf_odom.header.frame_id = "odom"
        tf_odom.child_frame_id = "base_footprint"
        tf_odom.transform.translation.x = self.world.x
        tf_odom.transform.translation.y = self.world.y
        tf_odom.transform.rotation.z = qz
        tf_odom.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf_odom)

        # 2. /odom
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_footprint"
        odom.pose.pose.position.x = self.world.x
        odom.pose.pose.position.y = self.world.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = self.world.linear_x
        odom.twist.twist.angular.z = self.world.angular_z
        self.odom_pub.publish(odom)

        # 3. /scan
        scan = LaserScan()
        scan.header.stamp = now
        scan.header.frame_id = "base_scan"
        scan.angle_min = 0.0
        scan.angle_max = 2.0 * math.pi * (359.0 / 360.0)
        scan.angle_increment = (2.0 * math.pi) / 360.0
        scan.scan_time = self.dt
        scan.range_min = MIN_VALID_RANGE
        scan.range_max = MAX_VALID_RANGE
        scan.ranges = self.world.scan(360)
        self.scan_pub.publish(scan)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimOdomTfNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
