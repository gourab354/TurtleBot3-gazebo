"""Unit and closed-loop simulation tests for wall_follower."""

import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from wall_follower.controller_logic import ControllerConfig, RobotController, clean
from wall_follower.sim_2d_world import World2D


class TestControllerAndSim(unittest.TestCase):
    def test_clean_filters_invalid_ranges(self) -> None:
        vals = [0.05, 0.12, 0.25, math.inf, math.nan, 3.5, 4.0]
        self.assertEqual(clean(vals), [0.25, 3.5])

    def test_avoid_mode_hysteresis(self) -> None:
        ctrl = RobotController(ControllerConfig(mode="avoid"))
        clear_scan = [2.0] * 360
        out = ctrl.step(clear_scan)
        self.assertEqual(out.state, "FORWARD")
        self.assertGreater(out.linear_x, 0.0)

        # Obstacle ahead at 0.35m, left clearer than right -> TURN_LEFT
        blocked = [2.0] * 360
        for i in range(0, 15):
            blocked[i] = 0.35
        for i in range(270, 320):
            blocked[i] = 0.6
        out = ctrl.step(blocked)
        self.assertEqual(out.state, "TURN_LEFT")
        self.assertEqual(out.linear_x, 0.0)
        self.assertGreater(out.angular_z, 0.0)

        # Hysteresis: front at 0.60m (< 0.7m resume_distance) -> keeps turning
        mid = [2.0] * 360
        mid[0] = 0.60
        out = ctrl.step(mid)
        self.assertEqual(out.state, "TURN_LEFT")

        # Front clears beyond 0.7m -> resumes FORWARD
        out = ctrl.step(clear_scan)
        self.assertEqual(out.state, "FORWARD")

    def test_wall_follow_p_controller(self) -> None:
        ctrl = RobotController(ControllerConfig(mode="wall_follow", target_distance=0.5, kp=1.5))

        # Too far from right wall (0.8m > 0.5m) -> negative angular_z (turn right)
        scan = [2.0] * 360
        for i in range(260, 280):
            scan[i] = 0.8
        out = ctrl.step(scan)
        self.assertEqual(out.state, "FOLLOW_WALL")
        self.assertLess(out.angular_z, 0.0)

        # Too close to right wall (0.3m < 0.5m) -> positive angular_z (turn left)
        for i in range(260, 280):
            scan[i] = 0.3
        out = ctrl.step(scan)
        self.assertEqual(out.state, "FOLLOW_WALL")
        self.assertGreater(out.angular_z, 0.0)

        # Wall lost (> 1.2m) -> FIND_WALL
        out = ctrl.step([2.5] * 360)
        self.assertEqual(out.state, "FIND_WALL")
        self.assertLess(out.angular_z, 0.0)

    def test_closed_loop_2d_world(self) -> None:
        for world_name in ("turtlebot3_world", "corridor"):
            world = World2D.preset(world_name)
            ctrl = RobotController(ControllerConfig(mode="wall_follow"))
            for _ in range(200):
                ranges = world.scan(360)
                self.assertEqual(len(ranges), 360)
                out = ctrl.step(ranges)
                world.step_physics(out.linear_x, out.angular_z, 0.05)
                self.assertTrue(0.2 < world.x < 5.8)
                self.assertTrue(0.2 < world.y < 5.8)


if __name__ == "__main__":
    unittest.main()
