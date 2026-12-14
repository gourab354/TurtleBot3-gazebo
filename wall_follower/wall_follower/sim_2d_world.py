"""Lightweight 2D TurtleBot3 kinematics and 360-degree LIDAR raycaster."""

from dataclasses import dataclass, field
import math
from typing import Sequence

from wall_follower.controller_logic import MAX_VALID_RANGE, MIN_VALID_RANGE


Segment = tuple[tuple[float, float], tuple[float, float]]
Circle = tuple[float, float, float]  # (cx, cy, radius)

ROBOT_RADIUS = 0.105  # TurtleBot3 Burger approximate radius (m)


def _ray_segment_intersect(
    ox: float,
    oy: float,
    dx: float,
    dy: float,
    seg: Segment,
) -> float | None:
    """Return distance along ray (ox, oy) + t*(dx, dy) to segment, or None."""
    (x1, y1), (x2, y2) = seg
    sx = x2 - x1
    sy = y2 - y1
    denom = dx * sy - dy * sx
    if abs(denom) < 1e-9:
        return None
    qpx = x1 - ox
    qpy = y1 - oy
    t = (qpx * sy - qpy * sx) / denom
    u = (qpx * dy - qpy * dx) / denom
    if t >= 0.0 and 0.0 <= u <= 1.0:
        return t
    return None


def _ray_circle_intersect(
    ox: float,
    oy: float,
    dx: float,
    dy: float,
    circle: Circle,
) -> float | None:
    """Return nearest positive distance along unit ray to circle, or None."""
    cx, cy, r = circle
    fx = ox - cx
    fy = oy - cy
    b = 2.0 * (fx * dx + fy * dy)
    c = fx * fx + fy * fy - r * r
    disc = b * b - 4.0 * c
    if disc < 0.0:
        return None
    sqrt_disc = math.sqrt(disc)
    t1 = (-b - sqrt_disc) * 0.5
    t2 = (-b + sqrt_disc) * 0.5
    if t1 >= 0.0:
        return t1
    if t2 >= 0.0:
        return t2
    return None


def _point_to_segment_dist(px: float, py: float, seg: Segment) -> float:
    (x1, y1), (x2, y2) = seg
    vx = x2 - x1
    vy = y2 - y1
    len_sq = vx * vx + vy * vy
    if len_sq < 1e-12:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * vx + (py - y1) * vy) / len_sq))
    proj_x = x1 + t * vx
    proj_y = y1 + t * vy
    return math.hypot(px - proj_x, py - proj_y)


def _box_segments(x0: float, y0: float, x1: float, y1: float) -> list[Segment]:
    return [
        ((x0, y0), (x1, y0)),
        ((x1, y0), (x1, y1)),
        ((x1, y1), (x0, y1)),
        ((x0, y1), (x0, y0)),
    ]


@dataclass
class World2D:
    """2D arena with walls, cylindrical obstacles, and TurtleBot3 state."""

    width: float = 6.0
    height: float = 6.0
    segments: list[Segment] = field(default_factory=list)
    circles: list[Circle] = field(default_factory=list)
    x: float = 1.2
    y: float = 1.2
    theta: float = 0.0
    linear_x: float = 0.0
    angular_z: float = 0.0
    collided: bool = False

    @classmethod
    def preset(cls, name: str = "turtlebot3_world") -> "World2D":
        """Create a preset 2D arena."""
        segments = _box_segments(0.2, 0.2, 5.8, 5.8)
        circles: list[Circle] = []

        if name == "corridor":
            # Inner island + protruding walls for outer/inner corner wall-following
            segments.extend(_box_segments(2.0, 2.0, 4.0, 4.0))
            segments.append(((0.2, 3.2), (1.1, 3.2)))
            segments.append(((4.7, 2.6), (5.8, 2.6)))
            return cls(segments=segments, circles=circles, x=1.0, y=0.9, theta=0.0)

        # Default: "turtlebot3_world"-inspired arena with pillars + inner wall
        for cx in (1.8, 3.0, 4.2):
            for cy in (1.8, 3.0, 4.2):
                if (cx, cy) == (3.0, 3.0):
                    continue
                circles.append((cx, cy, 0.22))
        segments.extend(_box_segments(2.55, 2.55, 3.45, 3.45))
        return cls(segments=segments, circles=circles, x=0.9, y=0.9, theta=0.2)

    def _is_colliding(self, x: float, y: float) -> bool:
        for seg in self.segments:
            if _point_to_segment_dist(x, y, seg) < ROBOT_RADIUS:
                return True
        for cx, cy, r in self.circles:
            if math.hypot(x - cx, y - cy) < (r + ROBOT_RADIUS):
                return True
        return False

    def step_physics(self, linear_x: float, angular_z: float, dt: float) -> None:
        """Advance differential-drive robot pose by dt seconds."""
        self.linear_x = linear_x
        self.angular_z = angular_z
        self.theta = (self.theta + angular_z * dt) % (2.0 * math.pi)

        nx = self.x + linear_x * math.cos(self.theta) * dt
        ny = self.y + linear_x * math.sin(self.theta) * dt
        if not self._is_colliding(nx, ny):
            self.x = nx
            self.y = ny
            self.collided = False
        else:
            self.collided = True

    def scan(self, num_rays: int = 360) -> list[float]:
        """Compute 360-degree LaserScan ranges (0=front, CCW, inf if >3.5m)."""
        ranges: list[float] = []
        for i in range(num_rays):
            angle = self.theta + (2.0 * math.pi * i / num_rays)
            dx = math.cos(angle)
            dy = math.sin(angle)
            best = MAX_VALID_RANGE + 1.0

            for seg in self.segments:
                t = _ray_segment_intersect(self.x, self.y, dx, dy, seg)
                if t is not None and t < best:
                    best = t
            for circle in self.circles:
                t = _ray_circle_intersect(self.x, self.y, dx, dy, circle)
                if t is not None and t < best:
                    best = t

            if best < MIN_VALID_RANGE or best > MAX_VALID_RANGE:
                ranges.append(math.inf)
            else:
                ranges.append(best)
        return ranges
