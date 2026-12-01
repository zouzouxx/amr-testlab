"""Differential-drive plant model with encoder odometry and a simulated IMU."""

from __future__ import annotations

import math
import random

from .geometry import Pose, clamp, wrap_angle
from .model import DriveCommand, RobotSpec


def integrate_pose(pose: Pose, linear: float, angular: float, dt: float) -> Pose:
    """Exact unicycle integration, stable for both straight and curved motion."""
    if abs(angular) < 1e-8:
        return Pose(
            pose.x + linear * math.cos(pose.theta) * dt,
            pose.y + linear * math.sin(pose.theta) * dt,
            wrap_angle(pose.theta),
        )
    next_theta = pose.theta + angular * dt
    radius = linear / angular
    return Pose(
        pose.x + radius * (math.sin(next_theta) - math.sin(pose.theta)),
        pose.y - radius * (math.cos(next_theta) - math.cos(pose.theta)),
        wrap_angle(next_theta),
    )


class DifferentialDriveRobot:
    """A small robot with rate-limited twists, wheel traction and odometry.

    ``linear`` / ``angular`` are the *commanded* body twist after acceleration
    limiting. ``actual_linear`` / ``actual_angular`` are what the chassis really
    does after wheel slip. Encoders sit on the commanded/commanded path, which
    is exactly why a slipping wheel produces odometry drift.
    """

    def __init__(self, start: Pose, spec: RobotSpec, rng: random.Random) -> None:
        self.spec = spec
        self.pose = start
        self.odom = start
        self.linear = 0.0
        self.angular = 0.0
        self.actual_linear = 0.0
        self.actual_angular = 0.0
        self.odom_linear = 0.0
        self.odom_angular = 0.0
        self.gyro_z = 0.0
        self.target_linear = 0.0
        self.target_angular = 0.0
        self.braking = False
        self.distance_travelled = 0.0
        self._rng = rng

    @property
    def is_stopped(self) -> bool:
        return abs(self.actual_linear) < 0.05 and abs(self.actual_angular) < 0.10

    def command(self, command: DriveCommand) -> None:
        self.target_linear = clamp(
            command.linear, -self.spec.max_reverse, self.spec.max_linear
        )
        self.target_angular = clamp(
            command.angular, -self.spec.max_angular, self.spec.max_angular
        )
        self.braking = False

    def brake(self) -> None:
        """Safety path: zero the target immediately and use emergency decel."""
        self.target_linear = 0.0
        self.target_angular = 0.0
        self.braking = True

    def apply_odom_offset(self, dx: float, dy: float) -> None:
        self.odom = Pose(
            self.odom.x + dx,
            self.odom.y + dy,
            self.odom.theta,
        )

    def step(
        self,
        dt: float,
        traction_left: float = 1.0,
        traction_right: float = 1.0,
    ) -> float:
        """Advance the plant one physics tick. Returns distance travelled."""
        accel = self.spec.emergency_decel if self.braking else self.spec.max_accel
        decel = self.spec.emergency_decel if self.braking else self.spec.max_decel

        delta_v = self.target_linear - self.linear
        if delta_v >= 0.0:
            self.linear += min(delta_v, accel * dt)
        else:
            self.linear += max(delta_v, -decel * dt)

        delta_w = self.target_angular - self.angular
        angular_limit = (
            self.spec.max_angular_accel * 1.5
            if self.braking
            else self.spec.max_angular_accel
        )
        if delta_w >= 0.0:
            self.angular += min(delta_w, angular_limit * dt)
        else:
            self.angular += max(delta_w, -angular_limit * dt)
        self.angular = clamp(self.angular, -self.spec.max_angular, self.spec.max_angular)

        half_base = self.spec.wheel_separation / 2.0
        wheel_left = self.linear - self.angular * half_base
        wheel_right = self.linear + self.angular * half_base
        actual_left = wheel_left * traction_left
        actual_right = wheel_right * traction_right
        actual_linear = (actual_left + actual_right) / 2.0
        actual_angular = (actual_right - actual_left) / self.spec.wheel_separation

        self.pose = integrate_pose(self.pose, actual_linear, actual_angular, dt)
        self.distance_travelled += abs(actual_linear) * dt

        # Encoders observe wheel rotation (with small noise), not the chassis
        # motion. A spinning wheel on a low-friction surface therefore advances
        # odometry without moving the robot.
        encoder_left = wheel_left + self._rng.gauss(0.0, self.spec.encoder_noise)
        encoder_right = wheel_right + self._rng.gauss(0.0, self.spec.encoder_noise)
        self.odom_linear = (encoder_left + encoder_right) / 2.0
        self.odom_angular = (encoder_right - encoder_left) / self.spec.wheel_separation
        self.odom = integrate_pose(self.odom, self.odom_linear, self.odom_angular, dt)

        self.actual_linear = actual_linear
        self.actual_angular = actual_angular
        self.gyro_z = actual_angular + self._rng.gauss(0.0, 0.01)
        return abs(actual_linear) * dt
