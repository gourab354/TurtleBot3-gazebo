"""Lightweight ROS 2 3D Voxel Mapper node for RViz2.

Converts the loop-closed 2D /map OccupancyGrid from slam_toolbox into:
  - /map_3d_voxels (visualization_msgs/Marker CUBE_LIST): extruded 3D obstacles
  - /map_3d_floor  (visualization_msgs/Marker CUBE_LIST): discovered 3D floor tiles
Uses ~15 MB RAM so 3D mapping runs smoothly alongside Gazebo on 8 GB RAM.
"""

from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker


class Mapper3DNode(Node):
    """Extrudes discovered /map cells into 3D voxel markers for RViz2."""

    def __init__(self) -> None:
        super().__init__("mapper_3d_node")

        self.declare_parameter("wall_height", 0.45)
        self.declare_parameter("wall_voxel_cells", 2)   # 2 * 0.05m = 0.10m voxels
        self.declare_parameter("floor_voxel_cells", 5)  # 5 * 0.05m = 0.25m floor tiles

        self.wall_height = float(self.get_parameter("wall_height").value)
        self.wall_step = max(1, int(self.get_parameter("wall_voxel_cells").value))
        self.floor_step = max(1, int(self.get_parameter("floor_voxel_cells").value))

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.map_sub = self.create_subscription(
            OccupancyGrid, "/map", self._on_map, map_qos
        )
        self.voxels_pub = self.create_publisher(Marker, "/map_3d_voxels", 1)
        self.floor_pub = self.create_publisher(Marker, "/map_3d_floor", 1)

        self.get_logger().info("mapper_3d_node started (publishing /map_3d_voxels & /map_3d_floor)")

    def _on_map(self, msg: OccupancyGrid) -> None:
        cols = msg.info.width
        rows = msg.info.height
        res = msg.info.resolution
        ox = msg.info.origin.position.x
        oy = msg.info.origin.position.y
        data = msg.data
        if cols == 0 or rows == 0 or len(data) != cols * rows:
            return

        # 1. Extruded 3D obstacle voxels
        wall_marker = Marker()
        wall_marker.header = msg.header
        wall_marker.ns = "slam_3d_walls"
        wall_marker.id = 0
        wall_marker.type = Marker.CUBE_LIST
        wall_marker.action = Marker.ADD
        wall_marker.pose.orientation.w = 1.0
        wall_size = self.wall_step * res
        wall_marker.scale.x = wall_size
        wall_marker.scale.y = wall_size
        wall_marker.scale.z = self.wall_height

        ws = self.wall_step
        half_w = wall_size * 0.5
        wall_color = ColorRGBA(r=0.22, g=0.74, b=0.97, a=0.92)
        for gy in range(0, rows, ws):
            for gx in range(0, cols, ws):
                occupied = False
                for dy in range(ws):
                    if gy + dy >= rows:
                        continue
                    row_off = (gy + dy) * cols
                    for dx in range(ws):
                        if gx + dx < cols and data[row_off + gx + dx] >= 50:
                            occupied = True
                            break
                    if occupied:
                        break
                if occupied:
                    pt = Point()
                    pt.x = ox + gx * res + half_w
                    pt.y = oy + gy * res + half_w
                    pt.z = self.wall_height * 0.5
                    wall_marker.points.append(pt)
                    wall_marker.colors.append(wall_color)

        if wall_marker.points:
            self.voxels_pub.publish(wall_marker)

        # 2. Discovered 3D floor tiles
        floor_marker = Marker()
        floor_marker.header = msg.header
        floor_marker.ns = "slam_3d_floor"
        floor_marker.id = 1
        floor_marker.type = Marker.CUBE_LIST
        floor_marker.action = Marker.ADD
        floor_marker.pose.orientation.w = 1.0
        floor_size = self.floor_step * res
        floor_marker.scale.x = floor_size
        floor_marker.scale.y = floor_size
        floor_marker.scale.z = 0.02

        fs = self.floor_step
        half_f = floor_size * 0.5
        floor_color = ColorRGBA(r=0.12, g=0.18, b=0.28, a=0.85)
        for gy in range(0, rows, fs):
            for gx in range(0, cols, fs):
                sgx = min(cols - 1, gx + fs // 2)
                sgy = min(rows - 1, gy + fs // 2)
                val = data[sgy * cols + sgx]
                if 0 <= val < 50:
                    pt = Point()
                    pt.x = ox + gx * res + half_f
                    pt.y = oy + gy * res + half_f
                    pt.z = -0.01
                    floor_marker.points.append(pt)
                    floor_marker.colors.append(floor_color)

        if floor_marker.points:
            self.floor_pub.publish(floor_marker)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Mapper3DNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
