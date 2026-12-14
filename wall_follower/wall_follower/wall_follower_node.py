"""ROS 2 Jazzy node for TurtleBot3 obstacle avoidance and right-wall following."""

from geometry_msgs.msg import Twist, TwistStamped
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from wall_follower.controller_logic import ControllerConfig, RobotController


class WallFollowerNode(Node):
    """Subscribes to /scan and publishes velocity commands to /cmd_vel."""

    def __init__(self) -> None:
        super().__init__("wall_follower")

        self.declare_parameter("mode", "wall_follow")
        self.declare_parameter("target_distance", 0.5)
        self.declare_parameter("kp", 1.5)
        self.declare_parameter("forward_speed", 0.14)
        self.declare_parameter("turn_speed", 0.8)
        self.declare_parameter("stop_distance", 0.5)
        self.declare_parameter("resume_distance", 0.7)
        self.declare_parameter("wall_lost_distance", 1.2)
        self.declare_parameter("max_angular_speed", 1.0)
        self.declare_parameter("use_stamped_vel", False)
        self.declare_parameter("vel_msg_type", "auto")  # auto | twist | twist_stamped

        self.use_stamped_vel = bool(self.get_parameter("use_stamped_vel").value)
        self.vel_msg_type = str(self.get_parameter("vel_msg_type").value).lower()
        self.controller = RobotController(self._read_config())
        self._last_state = ""
        self.cmd_pub = None
        self._detect_attempts = 0

        self.add_on_set_parameters_callback(self._on_param_update)

        self.scan_sub = self.create_subscription(
            LaserScan,
            "/scan",
            self._on_scan,
            qos_profile_sensor_data,
        )

        if self.use_stamped_vel or self.vel_msg_type == "twist_stamped":
            self._init_publisher(True)
        elif self.vel_msg_type == "twist":
            self._init_publisher(False)
        else:
            self._ensure_publisher()

        self.get_logger().info(
            f"wall_follower started (mode={self.controller.config.mode}, "
            f"vel_msg_type={self.vel_msg_type})"
        )

    def _init_publisher(self, stamped: bool) -> None:
        self.use_stamped_vel = stamped
        msg_type = TwistStamped if stamped else Twist
        self.cmd_pub = self.create_publisher(msg_type, "/cmd_vel", 10)
        self.get_logger().info(
            f"/cmd_vel publisher ready ({'TwistStamped' if stamped else 'Twist'})"
        )

    def _ensure_publisher(self) -> bool:
        if self.cmd_pub is not None:
            return True
        for info in self.get_subscriptions_info_by_topic("/cmd_vel"):
            if info.topic_type == "geometry_msgs/msg/TwistStamped":
                self._init_publisher(True)
                return True
            if info.topic_type == "geometry_msgs/msg/Twist":
                self._init_publisher(False)
                return True
        self._detect_attempts += 1
        if self._detect_attempts >= 20:
            self._init_publisher(False)
            return True
        return False

    def _read_config(self) -> ControllerConfig:
        return ControllerConfig(
            mode=str(self.get_parameter("mode").value),
            target_distance=float(self.get_parameter("target_distance").value),
            kp=float(self.get_parameter("kp").value),
            forward_speed=float(self.get_parameter("forward_speed").value),
            turn_speed=float(self.get_parameter("turn_speed").value),
            stop_distance=float(self.get_parameter("stop_distance").value),
            resume_distance=float(self.get_parameter("resume_distance").value),
            wall_lost_distance=float(self.get_parameter("wall_lost_distance").value),
            max_angular_speed=float(self.get_parameter("max_angular_speed").value),
        )

    def _on_param_update(self, params) -> SetParametersResult:
        cfg = self.controller.config
        for param in params:
            if param.name == "mode":
                if param.value not in ("avoid", "wall_follow"):
                    return SetParametersResult(
                        successful=False, reason="mode must be 'avoid' or 'wall_follow'"
                    )
                cfg.mode = str(param.value)
            elif hasattr(cfg, param.name):
                setattr(cfg, param.name, float(param.value))
        return SetParametersResult(successful=True)

    def _publish_cmd(self, linear_x: float, angular_z: float) -> None:
        if self.cmd_pub is None:
            return
        if self.use_stamped_vel:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "base_link"
            msg.twist.linear.x = linear_x
            msg.twist.angular.z = angular_z
            self.cmd_pub.publish(msg)
        else:
            msg = Twist()
            msg.linear.x = linear_x
            msg.angular.z = angular_z
            self.cmd_pub.publish(msg)

    def _on_scan(self, msg: LaserScan) -> None:
        if not self._ensure_publisher():
            return
        out = self.controller.step(msg.ranges)
        if out.state != self._last_state:
            self._last_state = out.state
            self.get_logger().info(
                f"State -> {out.state} (front={out.front_dist:.2f}m, right={out.right_dist:.2f}m)"
            )
        self._publish_cmd(out.linear_x, out.angular_z)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WallFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._publish_cmd(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
