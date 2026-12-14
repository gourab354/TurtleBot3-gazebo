"""Pure-Python obstacle avoidance and right-wall-following controller.

Shared between the ROS 2 Jazzy node and the lightweight 2D simulator so that
control logic can be developed and tuned on low-RAM machines without Gazebo.
"""

from dataclasses import dataclass
import math
from typing import Sequence


MIN_VALID_RANGE = 0.12
MAX_VALID_RANGE = 3.5


def clean(
    vals: Sequence[float],
    min_range: float = MIN_VALID_RANGE,
    max_range: float = MAX_VALID_RANGE,
) -> list[float]:
    """Filter out non-finite and out-of-bounds LIDAR readings."""
    return [v for v in vals if math.isfinite(v) and min_range < v <= max_range]


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def _sector_values(ranges: Sequence[float], start_deg: int, end_deg: int) -> list[float]:
    """Extract readings in [start_deg, end_deg) CCW from front (0 deg)."""
    n = len(ranges)
    if n == 0:
        return []
    if n == 360:
        s = start_deg % 360
        e = end_deg % 360
        if s < e:
            return list(ranges[s:e])
        return list(ranges[s:]) + list(ranges[:e])

    out: list[float] = []
    for deg in range(start_deg, end_deg):
        idx = int(round((deg % 360) * n / 360.0)) % n
        out.append(ranges[idx])
    return out


@dataclass
class ControllerConfig:
    """Tunable parameters for obstacle avoidance and wall following."""

    mode: str = "wall_follow"  # "avoid" or "wall_follow"
    target_distance: float = 0.5
    kp: float = 1.5
    forward_speed: float = 0.14
    turn_speed: float = 0.8
    stop_distance: float = 0.5
    resume_distance: float = 0.7
    wall_lost_distance: float = 1.2
    max_angular_speed: float = 1.0


@dataclass
class ControlOutput:
    """Velocity command and telemetry produced by one controller step."""

    linear_x: float
    angular_z: float
    state: str
    front_dist: float
    left_dist: float
    right_dist: float


class RobotController:
    """State-machine controller for TurtleBot3 obstacle avoidance & wall following."""

    def __init__(self, config: ControllerConfig | None = None) -> None:
        self.config = config or ControllerConfig()
        self._turning_state: str | None = None

    def reset(self) -> None:
        """Reset hysteresis state."""
        self._turning_state = None

    def step(self, ranges: Sequence[float]) -> ControlOutput:
        """Compute linear/angular velocity from a 360-degree LaserScan array."""
        cfg = self.config

        front_vals = clean(_sector_values(ranges, 340, 360) + _sector_values(ranges, 0, 20))
        left_vals = clean(_sector_values(ranges, 30, 90))
        right_vals = clean(_sector_values(ranges, 270, 330))
        right_wall_vals = clean(_sector_values(ranges, 250, 290))

        front = min(front_vals, default=MAX_VALID_RANGE)
        left = min(left_vals, default=MAX_VALID_RANGE)
        right = min(right_vals, default=MAX_VALID_RANGE)
        right_wall = min(right_wall_vals, default=MAX_VALID_RANGE)

        # Hysteresis: once turning due to a front obstacle, keep turning until
        # front distance exceeds resume_distance to avoid corner oscillation.
        if self._turning_state is not None:
            if front < cfg.resume_distance:
                ang = cfg.turn_speed if self._turning_state == "TURN_LEFT" else -cfg.turn_speed
                return ControlOutput(0.0, ang, self._turning_state, front, left, right_wall)
            self._turning_state = None

        if front < cfg.stop_distance:
            if cfg.mode == "avoid":
                self._turning_state = "TURN_LEFT" if left > right else "TURN_RIGHT"
            else:
                # In right-wall following, always turn left when blocked ahead.
                self._turning_state = "TURN_LEFT"
            ang = cfg.turn_speed if self._turning_state == "TURN_LEFT" else -cfg.turn_speed
            return ControlOutput(0.0, ang, self._turning_state, front, left, right_wall)

        if cfg.mode == "avoid":
            return ControlOutput(cfg.forward_speed, 0.0, "FORWARD", front, left, right_wall)

        # Right-wall following mode
        if right_wall > cfg.wall_lost_distance:
            # Outer corner or open space: slow down and curve right to re-acquire wall.
            return ControlOutput(
                linear_x=0.6 * cfg.forward_speed,
                angular_z=-0.6 * cfg.turn_speed,
                state="FIND_WALL",
                front_dist=front,
                left_dist=left,
                right_dist=right_wall,
            )

        error = right_wall - cfg.target_distance
        angular_z = _clamp(-cfg.kp * error, -cfg.max_angular_speed, cfg.max_angular_speed)
        return ControlOutput(
            linear_x=cfg.forward_speed,
            angular_z=angular_z,
            state="FOLLOW_WALL",
            front_dist=front,
            left_dist=left,
            right_dist=right_wall,
        )
