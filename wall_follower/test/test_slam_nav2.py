"""Tests for OccupancyGridSLAM, Costmap2D, A* planner, and RegulatedPurePursuit."""

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from wall_follower.sim_2d_world import World2D
from wall_follower.slam_nav2_core import (
    Costmap2D,
    OccupancyGridAdapter,
    OccupancyGridSLAM,
    RegulatedPurePursuit,
    astar_plan,
    find_frontier_goal,
)


class TestSlamNav2(unittest.TestCase):
    def test_slam_mapping_and_astar_navigation(self) -> None:
        world = World2D.preset("turtlebot3_world")
        slam = OccupancyGridSLAM(world.width, world.height, resolution=0.05)
        costmap = Costmap2D(slam, lethal_radius=0.14, inflation_radius=0.28)
        ctrl = RegulatedPurePursuit()

        # Initial scan populates free & occupied cells
        ranges = world.scan(360)
        slam.update(world.x, world.y, world.theta, ranges, step_rays=2)
        costmap.rebuild()

        rx, ry = slam.world_to_grid(world.x, world.y)
        self.assertEqual(slam.cell_state(rx, ry), 0)

        goal = find_frontier_goal(costmap, (world.x, world.y))
        self.assertIsNotNone(goal)

        path = astar_plan(costmap, (world.x, world.y), goal)
        self.assertGreater(len(path), 2)

        # Run 80 closed-loop SLAM + Nav2 steps
        for step in range(80):
            ranges = world.scan(360)
            slam.update(world.x, world.y, world.theta, ranges, step_rays=2)
            if step % 5 == 0:
                costmap.rebuild()
                if goal is None or not path:
                    goal = find_frontier_goal(costmap, (world.x, world.y))
                if goal is not None:
                    path = astar_plan(costmap, (world.x, world.y), goal)
            out = ctrl.compute(world.x, world.y, world.theta, path, ranges)
            if out.goal_reached:
                goal = None
                path = []
            world.step_physics(out.linear_x, out.angular_z, 0.05)
            self.assertTrue(0.2 < world.x < 5.8)
            self.assertTrue(0.2 < world.y < 5.8)

    def test_ros_occupancy_grid_adapter_a_to_b(self) -> None:
        # Simulate a 4m x 4m /map with negative origin (-2.0, -2.0) at 0.05m/cell
        cols, rows = 80, 80
        data = [0] * (cols * rows)
        # Place a wall across x=0.0 (col 40) from y=-1.0 to y=1.0
        for gy in range(20, 60):
            data[gy * cols + 40] = 100

        grid = OccupancyGridAdapter(
            cols=cols, rows=rows, resolution=0.05, origin_x=-2.0, origin_y=-2.0, data=data
        )
        costmap = Costmap2D(grid, lethal_radius=0.14, inflation_radius=0.28)
        costmap.rebuild()

        path = astar_plan(costmap, (-1.0, 0.0), (1.0, 0.0))
        self.assertGreater(len(path), 10)
        # Ensure path goes around the wall instead of crossing lethal cells at (0.0, y in [-1, 1])
        for px, py in path:
            gx, gy = grid.world_to_grid(px, py)
            self.assertLess(costmap.costs[gy * cols + gx], Costmap2D.INSCRIBED)


if __name__ == "__main__":
    unittest.main()
