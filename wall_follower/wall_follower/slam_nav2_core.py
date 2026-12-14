"""Pure-Python Occupancy Grid SLAM, Inflation Costmap, A* Global Planner,
Frontier Explorer, and Regulated Pure Pursuit Local Controller.

Models the real ROS 2 `slam_toolbox` + `nav2` pipeline in < 10 MB RAM.
"""

from dataclasses import dataclass
import heapq
import math
from typing import Sequence

from wall_follower.controller_logic import MAX_VALID_RANGE, MIN_VALID_RANGE


def _bresenham(x0: int, y0: int, x1: int, y1: int) -> list[tuple[int, int]]:
    """Return grid cells along line from (x0, y0) to (x1, y1)."""
    cells: list[tuple[int, int]] = []
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    x, y = x0, y0
    while True:
        cells.append((x, y))
        if x == x1 and y == y1:
            break
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x += sx
        if e2 < dx:
            err += dx
            y += sy
    return cells


class OccupancyGridSLAM:
    """2D log-odds occupancy grid mapper (equivalent to slam_toolbox /map)."""

    def __init__(self, width_m: float = 6.0, height_m: float = 6.0, resolution: float = 0.05) -> None:
        self.width_m = width_m
        self.height_m = height_m
        self.resolution = resolution
        self.cols = int(round(width_m / resolution))
        self.rows = int(round(height_m / resolution))
        self.log_odds = [0.0] * (self.cols * self.rows)

    def reset(self) -> None:
        self.log_odds = [0.0] * (self.cols * self.rows)

    def world_to_grid(self, x: float, y: float) -> tuple[int, int]:
        gx = int(x / self.resolution)
        gy = int(y / self.resolution)
        return max(0, min(self.cols - 1, gx)), max(0, min(self.rows - 1, gy))

    def grid_to_world(self, gx: int, gy: int) -> tuple[float, float]:
        return (gx + 0.5) * self.resolution, (gy + 0.5) * self.resolution

    def cell_state(self, gx: int, gy: int) -> int:
        """Return -1 (unknown), 0 (free), or 100 (occupied)."""
        val = self.log_odds[gy * self.cols + gx]
        if val > 0.45:
            return 100
        if val < -0.35:
            return 0
        return -1

    def update(self, x: float, y: float, theta: float, ranges: Sequence[float], step_rays: int = 2) -> None:
        """Integrate a 360-deg LaserScan into the occupancy grid."""
        sx, sy = self.world_to_grid(x, y)
        n = len(ranges)
        for i in range(0, n, step_rays):
            r = ranges[i]
            hit = math.isfinite(r) and MIN_VALID_RANGE < r <= MAX_VALID_RANGE
            dist = r if hit else MAX_VALID_RANGE
            ang = theta + (2.0 * math.pi * i / n)
            hx = x + dist * math.cos(ang)
            hy = y + dist * math.sin(ang)
            ex, ey = self.world_to_grid(hx, hy)

            line = _bresenham(sx, sy, ex, ey)
            for cx, cy in line[:-1]:
                idx = cy * self.cols + cx
                self.log_odds[idx] = max(-4.0, self.log_odds[idx] - 0.35)
            if hit:
                idx = ey * self.cols + ex
                self.log_odds[idx] = min(4.0, self.log_odds[idx] + 0.85)


class OccupancyGridAdapter:
    """Adapter exposing a ROS 2 nav_msgs/OccupancyGrid with arbitrary origin."""

    def __init__(
        self,
        cols: int = 1,
        rows: int = 1,
        resolution: float = 0.05,
        origin_x: float = 0.0,
        origin_y: float = 0.0,
        data: Sequence[int] = (-1,),
    ) -> None:
        self.cols = cols
        self.rows = rows
        self.resolution = resolution
        self.origin_x = origin_x
        self.origin_y = origin_y
        self.data = list(data)

    def world_to_grid(self, x: float, y: float) -> tuple[int, int]:
        gx = int((x - self.origin_x) / self.resolution)
        gy = int((y - self.origin_y) / self.resolution)
        return max(0, min(self.cols - 1, gx)), max(0, min(self.rows - 1, gy))

    def grid_to_world(self, gx: int, gy: int) -> tuple[float, float]:
        return (
            self.origin_x + (gx + 0.5) * self.resolution,
            self.origin_y + (gy + 0.5) * self.resolution,
        )

    def cell_state(self, gx: int, gy: int) -> int:
        val = self.data[gy * self.cols + gx]
        if val < 0:
            return -1
        if val >= 50:
            return 100
        return 0


class Costmap2D:
    """Nav2-style 2D inflation costmap derived from OccupancyGridSLAM or OccupancyGridAdapter."""

    LETHAL = 254.0
    INSCRIBED = 253.0

    def __init__(self, slam, lethal_radius: float = 0.14, inflation_radius: float = 0.30) -> None:
        self.slam = slam
        self.lethal_radius = lethal_radius
        self.inflation_radius = inflation_radius
        self.cols = slam.cols
        self.rows = slam.rows
        self._init_kernel(slam.resolution)
        self.costs = [1.0] * (self.cols * self.rows)

    def _init_kernel(self, resolution: float) -> None:
        self.lethal_cells = max(1, int(math.ceil(self.lethal_radius / resolution)))
        self.infl_cells = max(
            self.lethal_cells + 1, int(math.ceil(self.inflation_radius / resolution))
        )
        self._offsets: list[tuple[int, int, float]] = []
        for dy in range(-self.infl_cells, self.infl_cells + 1):
            for dx in range(-self.infl_cells, self.infl_cells + 1):
                d = math.hypot(dx, dy)
                if d <= self.infl_cells:
                    self._offsets.append((dx, dy, d))

    def set_grid(self, grid) -> None:
        """Attach a new grid (e.g., resized ROS 2 /map) and refresh inflation kernel."""
        res_changed = abs(grid.resolution - self.slam.resolution) > 1e-6
        self.slam = grid
        self.cols = grid.cols
        self.rows = grid.rows
        if res_changed:
            self._init_kernel(grid.resolution)

    def rebuild(self) -> None:
        cols, rows = self.cols, self.rows
        costs = [1.0] * (cols * rows)
        cell_state = self.slam.cell_state

        for gy in range(rows):
            row_off = gy * cols
            for gx in range(cols):
                st = cell_state(gx, gy)
                if st == -1:
                    if costs[row_off + gx] < 4.0:
                        costs[row_off + gx] = 4.0
                elif st == 100:
                    for dx, dy, d in self._offsets:
                        nx, ny = gx + dx, gy + dy
                        if 0 <= nx < cols and 0 <= ny < rows:
                            if d <= self.lethal_cells:
                                c = self.LETHAL
                            else:
                                ratio = 1.0 - (d - self.lethal_cells) / max(
                                    1.0, self.infl_cells - self.lethal_cells
                                )
                                c = 20.0 + 180.0 * (ratio * ratio)
                            nidx = ny * cols + nx
                            if c > costs[nidx]:
                                costs[nidx] = c
        self.costs = costs


def _nudge_non_lethal(
    costmap: Costmap2D, gx: int, gy: int, max_radius: int
) -> tuple[int, int] | None:
    cols, rows = costmap.cols, costmap.rows
    if costmap.costs[gy * cols + gx] < Costmap2D.INSCRIBED:
        return (gx, gy)
    best = None
    best_d = 1e9
    for dy in range(-max_radius, max_radius + 1):
        for dx in range(-max_radius, max_radius + 1):
            nx, ny = gx + dx, gy + dy
            if (
                0 <= nx < cols
                and 0 <= ny < rows
                and costmap.costs[ny * cols + nx] < Costmap2D.INSCRIBED
            ):
                d = dx * dx + dy * dy
                if d < best_d:
                    best_d = d
                    best = (nx, ny)
    return best


def astar_plan(
    costmap: Costmap2D,
    start_xy: tuple[float, float],
    goal_xy: tuple[float, float],
    allow_unknown: bool = True,
) -> list[tuple[float, float]]:
    """8-connected A* global planner on the inflated Nav2 costmap."""
    slam = costmap.slam
    sx, sy = slam.world_to_grid(*start_xy)
    gx, gy = slam.world_to_grid(*goal_xy)
    cols, rows = costmap.cols, costmap.rows

    nudged_start = _nudge_non_lethal(costmap, sx, sy, max_radius=4)
    if nudged_start is not None:
        sx, sy = nudged_start

    nudged_goal = _nudge_non_lethal(costmap, gx, gy, max_radius=2)
    if nudged_goal is None:
        return []
    gx, gy = nudged_goal

    neighbors = [
        (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
        (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142),
    ]

    start = (sx, sy)
    goal = (gx, gy)
    pq: list[tuple[float, int, int]] = [(0.0, sx, sy)]
    g_score: dict[tuple[int, int], float] = {start: 0.0}
    came_from: dict[tuple[int, int], tuple[int, int]] = {}
    closed: set[tuple[int, int]] = set()

    while pq:
        _, cx, cy = heapq.heappop(pq)
        cur = (cx, cy)
        if cur in closed:
            continue
        if cur == goal:
            path_cells: list[tuple[int, int]] = [cur]
            while cur in came_from:
                cur = came_from[cur]
                path_cells.append(cur)
            path_cells.reverse()
            return [slam.grid_to_world(px, py) for px, py in path_cells]
        closed.add(cur)

        cur_g = g_score[cur]
        for dx, dy, step_len in neighbors:
            nx, ny = cx + dx, cy + dy
            if not (0 <= nx < cols and 0 <= ny < rows):
                continue
            nxt = (nx, ny)
            if nxt in closed:
                continue
            c = costmap.costs[ny * cols + nx]
            if c >= Costmap2D.INSCRIBED:
                continue
            if not allow_unknown and slam.cell_state(nx, ny) == -1:
                continue

            tentative_g = cur_g + step_len * (1.0 + c * 0.08)
            if tentative_g < g_score.get(nxt, 1e18):
                g_score[nxt] = tentative_g
                came_from[nxt] = cur
                h = math.hypot(gx - nx, gy - ny)
                heapq.heappush(pq, (tentative_g + h, nx, ny))
    return []


def find_frontier_goal(
    costmap: Costmap2D,
    robot_xy: tuple[float, float],
    min_dist: float = 0.55,
) -> tuple[float, float] | None:
    """Pick the nearest reachable frontier (free cell bordering unknown space)."""
    slam = costmap.slam
    cols, rows = slam.cols, slam.rows
    rx, ry = robot_xy
    candidates: list[tuple[float, float, float]] = []

    for gy in range(2, rows - 2, 2):
        for gx in range(2, cols - 2, 2):
            if slam.cell_state(gx, gy) != 0:
                continue
            if costmap.costs[gy * cols + gx] >= Costmap2D.INSCRIBED:
                continue
            # Check 4-neighbors for unknown cell
            has_unknown = any(
                slam.cell_state(gx + dx, gy + dy) == -1
                for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1))
            )
            if not has_unknown:
                continue
            wx, wy = slam.grid_to_world(gx, gy)
            d = math.hypot(wx - rx, wy - ry)
            if d >= min_dist:
                candidates.append((d, wx, wy))

    if not candidates:
        return None
    candidates.sort(key=lambda item: item[0])
    for _, wx, wy in candidates[:8]:
        if astar_plan(costmap, robot_xy, (wx, wy)):
            return (wx, wy)
    return None


@dataclass
class Nav2Output:
    linear_x: float
    angular_z: float
    status: str
    goal_reached: bool = False


class RegulatedPurePursuit:
    """Nav2-style local trajectory tracker with in-place rotation & collision guard."""

    def __init__(
        self,
        lookahead: float = 0.35,
        max_linear: float = 0.22,
        max_angular: float = 1.2,
        goal_tolerance: float = 0.16,
    ) -> None:
        self.lookahead = lookahead
        self.max_linear = max_linear
        self.max_angular = max_angular
        self.goal_tolerance = goal_tolerance

    def compute(
        self,
        x: float,
        y: float,
        theta: float,
        path: Sequence[tuple[float, float]],
        ranges: Sequence[float],
    ) -> Nav2Output:
        if not path:
            return Nav2Output(0.0, 0.0, "IDLE")

        gx, gy = path[-1]
        if math.hypot(gx - x, gy - y) <= self.goal_tolerance:
            return Nav2Output(0.0, 0.0, "GOAL_REACHED", goal_reached=True)

        # Find lookahead waypoint along path
        target = path[-1]
        for px, py in path:
            if math.hypot(px - x, py - y) >= self.lookahead:
                target = (px, py)
                break

        angle_to_target = math.atan2(target[1] - y, target[0] - x)
        heading_err = math.atan2(
            math.sin(angle_to_target - theta),
            math.cos(angle_to_target - theta),
        )

        # Check immediate front clearance for safety
        n = len(ranges)
        front_dists = [
            ranges[i]
            for i in list(range(0, 18)) + list(range(n - 18, n))
            if math.isfinite(ranges[i]) and ranges[i] > MIN_VALID_RANGE
        ]
        min_front = min(front_dists, default=MAX_VALID_RANGE)

        if abs(heading_err) > 0.65:
            ang = max(-self.max_angular, min(self.max_angular, 1.8 * heading_err))
            return Nav2Output(0.0, ang, "ROTATE_TO_PATH")

        if min_front < 0.22:
            # Emergency local turn away from close obstacle
            return Nav2Output(0.0, 0.8 if heading_err >= 0 else -0.8, "OBSTACLE_GUARD")

        # Curvature-regulated linear speed (slows on tight turns)
        curvature_scale = max(0.25, 1.0 - abs(heading_err) / 0.8)
        lin = self.max_linear * curvature_scale
        ang = max(-self.max_angular, min(self.max_angular, 2.0 * heading_err))
        return Nav2Output(lin, ang, "NAVIGATING")
