"""Waypoint mission and a small pure-pursuit-style navigation controller."""

from __future__ import annotations

import math
from dataclasses import dataclass

from .geometry import Pose, Vec2, angle_diff, clamp
from .model import DriveCommand, LidarScan, RobotSpec


@dataclass(slots=True)
class Mission:
    waypoints: tuple[Vec2, ...]
    tolerance: float
    index: int = 0
    completed: bool = False
    completed_at: float | None = None

    def update(self, pose: Pose, time_s: float) -> bool:
        if self.completed:
            return True
        while self.index < len(self.waypoints):
            target = self.waypoints[self.index]
            if pose.position.distance_to(target) <= self.tolerance:
                self.index += 1
            else:
                break
        if self.index >= len(self.waypoints):
            self.completed = True
            self.completed_at = time_s
        return self.completed

    @property
    def target(self) -> Vec2:
        if not self.waypoints:
            return Vec2(0.0, 0.0)
        return self.waypoints[min(self.index, len(self.waypoints) - 1)]

    @property
    def progress(self) -> float:
        if not self.waypoints:
            return 1.0
        return min(1.0, self.index / len(self.waypoints))


class NavigationController:
    """Reach waypoints, slow near obstacles, rotate before translating.

    The controller consumes *odometry*, exactly like a real navigation stack,
    while the world and metrics use ground truth. That separation is what lets
    the test suite detect localization and odometry faults.
    """

    def __init__(self, spec: RobotSpec) -> None:
        self.spec = spec

    def compute(
        self,
        pose: Pose,
        scan: LidarScan | None,
        target: Vec2,
        speed_scale: float = 1.0,
        current_speed: float = 0.0,
    ) -> DriveCommand:
        delta = target - pose.position
        distance = delta.norm
        if distance < 0.04:
            return DriveCommand.stop()

        heading_error = angle_diff(math.atan2(delta.y, delta.x), pose.theta)
        if abs(heading_error) > 0.55:
            angular = clamp(2.2 * heading_error, -self.spec.max_angular, self.spec.max_angular)
            return DriveCommand(0.0, angular)

        speed = min(self.spec.max_linear, 0.9 * distance + 0.10)
        speed *= max(0.30, math.cos(heading_error))
        speed *= clamp(speed_scale, 0.0, 1.0)

        if scan is not None:
            front = scan.front_min(math.radians(30.0), max_range=3.5)
            # A speed-dependent protective field: at 1.2 m/s the robot starts
            # stopping with ~0.9 m of free space, enough to absorb braking and
            # a crossing pedestrian. The cone is narrow enough to ignore the
            # corridor walls at roughly 45 degrees.
            stop_distance = 0.55 + 0.30 * max(0.0, current_speed)
            slow_distance = stop_distance + 0.60
            if front < stop_distance:
                speed = 0.0
            elif front < slow_distance:
                speed *= max(0.10, (front - stop_distance) / 0.60)

        angular = clamp(2.0 * heading_error, -self.spec.max_angular, self.spec.max_angular)
        return DriveCommand(speed, angular)
