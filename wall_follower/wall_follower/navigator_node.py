"""Lightweight ROS 2 A->B Navigator with SLAM Costmap, A* Planner & Obstacle Avoidance.

Replaces the heavy 8-server Nav2 stack (~1.5 GB RAM) with a single ~30 MB node:
  - Builds an inflated Costmap2D from slam_toolbox /map
  - Plans obstacle-free paths with A* (/plan) whenever you mark a goal in RViz2
    via "2D Goal Pose" (/goal_pose) or "Publish Point" (/clicked_point)
  - Tracks the path using RegulatedPurePursuit + live /scan obstacle avoidance
  - While idle (no goal marked), optionally auto-explores using wall_follower
"""

from collections import deque
import math

from geometry_msgs.msg import PointStamped, PoseStamped, Twist, TwistStamped
from nav_msgs.msg import OccupancyGrid, Path
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

from wall_follower.controller_logic import ControllerConfig, RobotController
from wall_follower.slam_nav2_core import (
    Costmap2D,
    OccupancyGridAdapter,
    RegulatedPurePursuit,
    astar_plan,
)


def _quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


class NavigatorNode(Node):
    """Subscribes to /map, /scan, /goal_pose; plans & drives A->B avoiding obstacles."""

    def __init__(self) -> None:
        super().__init__("navigator_node")

        self.declare_parameter("auto_explore", True)
        self.declare_parameter("explore_mode", "wall_follow")
        self.declare_parameter("waypoint_mode", False)
        self.declare_parameter("max_linear_speed", 0.18)
        self.declare_parameter("max_angular_speed", 1.0)
        self.declare_parameter("lethal_radius", 0.14)
        self.declare_parameter("inflation_radius", 0.28)
        self.declare_parameter("goal_tolerance", 0.18)
        self.declare_parameter("use_stamped_vel", False)
        self.declare_parameter("vel_msg_type", "auto")

        self.auto_explore = bool(self.get_parameter("auto_explore").value)
        self.waypoint_mode = bool(self.get_parameter("waypoint_mode").value)
        self.use_stamped_vel = bool(self.get_parameter("use_stamped_vel").value)
        self.vel_msg_type = str(self.get_parameter("vel_msg_type").value).lower()

        self.grid = OccupancyGridAdapter()
        self.costmap = Costmap2D(
            self.grid,
            lethal_radius=float(self.get_parameter("lethal_radius").value),
            inflation_radius=float(self.get_parameter("inflation_radius").value),
        )
        self.has_map = False

        self.pursuit = RegulatedPurePursuit(
            lookahead=0.35,
            max_linear=float(self.get_parameter("max_linear_speed").value),
            max_angular=float(self.get_parameter("max_angular_speed").value),
            goal_tolerance=float(self.get_parameter("goal_tolerance").value),
        )
        self.explorer = RobotController(
            ControllerConfig(mode=str(self.get_parameter("explore_mode").value))
        )

        self.goal_queue: deque[tuple[float, float]] = deque()
        self.active_goal: tuple[float, float] | None = None
        self.path: list[tuple[float, float]] = []
        self._last_status = ""
        self._replan_counter = 0
        self.cmd_pub = None
        self._detect_attempts = 0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(OccupancyGrid, "/map", self._on_map, map_qos)
        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "/goal_pose", self._on_goal_pose, 10)
        self.create_subscription(PointStamped, "/clicked_point", self._on_clicked_point, 10)

        self.plan_pub = self.create_publisher(Path, "/plan", 1)
        self.goal_marker_pub = self.create_publisher(Marker, "/goal_marker", 1)

        if self.use_stamped_vel or self.vel_msg_type == "twist_stamped":
            self._init_publisher(True)
        elif self.vel_msg_type == "twist":
            self._init_publisher(False)
        else:
            self._ensure_publisher()

        self.get_logger().info(
            "navigator_node ready! Use RViz2 '2D Goal Pose' or 'Publish Point' to navigate A->B."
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

    def _get_robot_pose(self) -> tuple[float, float, float] | None:
        try:
            tf = self.tf_buffer.lookup_transform(
                "map", "base_footprint", Time(), timeout=Duration(seconds=0.05)
            )
            t = tf.transform.translation
            r = tf.transform.rotation
            return float(t.x), float(t.y), _quat_to_yaw(r.x, r.y, r.z, r.w)
        except TransformException:
            return None

    def _set_goal(self, gx: float, gy: float) -> None:
        if self.waypoint_mode and self.active_goal is not None:
            self.goal_queue.append((gx, gy))
            self.get_logger().info(f"Queued waypoint ({gx:.2f}, {gy:.2f}) [queue={len(self.goal_queue)}]")
            return

        self.goal_queue.clear()
        self.active_goal = (gx, gy)
        self.get_logger().info(f"New Goal B set: ({gx:.2f}, {gy:.2f})")
        self._publish_goal_marker(gx, gy)
        self._replan()

    def _on_goal_pose(self, msg: PoseStamped) -> None:
        self._set_goal(msg.pose.position.x, msg.pose.position.y)

    def _on_clicked_point(self, msg: PointStamped) -> None:
        self._set_goal(msg.point.x, msg.point.y)

    def _on_map(self, msg: OccupancyGrid) -> None:
        if msg.info.width == 0 or msg.info.height == 0:
            return
        self.grid = OccupancyGridAdapter(
            cols=msg.info.width,
            rows=msg.info.height,
            resolution=msg.info.resolution,
            origin_x=msg.info.origin.position.x,
            origin_y=msg.info.origin.position.y,
            data=msg.data,
        )
        self.costmap.set_grid(self.grid)
        self.costmap.rebuild()
        self.has_map = True

        if self.active_goal is not None:
            self._replan()

    def _replan(self) -> None:
        if not self.has_map or self.active_goal is None:
            return
        pose = self._get_robot_pose()
        if pose is None:
            return
        rx, ry, _ = pose
        new_path = astar_plan(self.costmap, (rx, ry), self.active_goal, allow_unknown=True)
        if new_path:
            self.path = new_path
            self._publish_path(new_path)
        else:
            self.get_logger().warn(
                f"No obstacle-free path to ({self.active_goal[0]:.2f}, {self.active_goal[1]:.2f})"
            )
            self.path = []
            self._publish_path([])

    def _publish_path(self, pts: list[tuple[float, float]]) -> None:
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        for wx, wy in pts:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = wx
            ps.pose.position.y = wy
            ps.pose.position.z = 0.03
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.plan_pub.publish(msg)

    def _publish_goal_marker(self, gx: float, gy: float, delete: bool = False) -> None:
        m = Marker()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "map"
        m.ns = "nav_goal"
        m.id = 0
        m.type = Marker.ARROW
        m.action = Marker.DELETE if delete else Marker.ADD
        m.pose.position.x = gx
        m.pose.position.y = gy
        m.pose.position.z = 0.45
        # Point arrow straight down onto the goal
        m.pose.orientation.y = 0.7071
        m.pose.orientation.w = 0.7071
        m.scale.x = 0.35
        m.scale.y = 0.08
        m.scale.z = 0.08
        m.color.r = 0.96
        m.color.g = 0.25
        m.color.b = 0.37
        m.color.a = 1.0
        self.goal_marker_pub.publish(m)

    def _on_scan(self, msg: LaserScan) -> None:
        if not self._ensure_publisher():
            return

        if self.active_goal is not None:
            pose = self._get_robot_pose()
            if pose is None:
                self._publish_cmd(0.0, 0.0)
                return

            self._replan_counter += 1
            if not self.path and self._replan_counter % 10 == 0:
                self._replan()

            rx, ry, rtheta = pose
            out = self.pursuit.compute(rx, ry, rtheta, self.path, msg.ranges)

            if out.status != self._last_status:
                self._last_status = out.status
                self.get_logger().info(f"Navigator -> {out.status}")

            if out.goal_reached:
                self._publish_cmd(0.0, 0.0)
                self.get_logger().info(
                    f"Reached goal ({self.active_goal[0]:.2f}, {self.active_goal[1]:.2f})!"
                )
                if self.goal_queue:
                    nx, ny = self.goal_queue.popleft()
                    self.active_goal = (nx, ny)
                    self._publish_goal_marker(nx, ny)
                    self._replan()
                else:
                    self._publish_goal_marker(0.0, 0.0, delete=True)
                    self.active_goal = None
                    self.path = []
                    self._publish_path([])
                    # Stop after reaching user's marked goal
                    self.auto_explore = False
                return

            self._publish_cmd(out.linear_x, out.angular_z)
            return

        if self.auto_explore:
            out = self.explorer.step(msg.ranges)
            if out.state != self._last_status:
                self._last_status = out.state
                self.get_logger().info(f"AutoExplore -> {out.state}")
            self._publish_cmd(out.linear_x, out.angular_z)
        else:
            self._publish_cmd(0.0, 0.0)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = NavigatorNode()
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
