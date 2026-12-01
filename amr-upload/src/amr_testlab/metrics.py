"""Metric collection from ground truth and on-board estimates."""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from .geometry import Pose, Vec2, point_to_polyline
from .model import RobotSpec


@dataclass(slots=True)
class MetricsCollector:
    route: tuple[Vec2, ...]
    robot_spec: RobotSpec
    samples: list[tuple[float, float, float, float, float]] = field(default_factory=list)
    clearances: list[float] = field(default_factory=list)
    cross_track_errors: list[float] = field(default_factory=list)
    speeds: list[float] = field(default_factory=list)
    collisions: int = 0
    first_collision: tuple[float, float, float] | None = None
    _was_colliding: bool = False

    def update(
        self,
        time_s: float,
        pose: Pose,
        odom: Pose,
        speed: float,
        record: bool,
        world_clearance: float,
    ) -> None:
        self.speeds.append(abs(speed))
        self.clearances.append(world_clearance)
        error = point_to_polyline(pose.position, self.route)
        self.cross_track_errors.append(error)

        colliding = world_clearance < 0.0
        if colliding and not self._was_colliding:
            self.collisions += 1
            self.first_collision = (time_s, pose.x, pose.y)
        self._was_colliding = colliding

        if record:
            self.samples.append((time_s, pose.x, pose.y, pose.theta, speed))

    def finalize(
        self,
        *,
        completed: bool,
        completed_at: float | None,
        sim_time_s: float,
        mission_progress: float,
        final_pose: Pose,
        final_odom: Pose,
        final_goal: Vec2,
        safety_interventions: int,
        sensor_timeout_count: int,
        slip_detected: bool,
        localization_jump_detected: bool,
        estop_response_ms: float | None,
        estop_stop_time_ms: float | None,
        stopping_distance_m: float | None,
        fault_count: int,
    ) -> dict:
        path_length = 0.0
        for index in range(1, len(self.samples)):
            previous = self.samples[index - 1]
            current = self.samples[index]
            path_length += math.hypot(current[1] - previous[1], current[2] - previous[2])

        rmse = (
            math.sqrt(
                sum(error * error for error in self.cross_track_errors)
                / len(self.cross_track_errors)
            )
            if self.cross_track_errors
            else 0.0
        )
        max_cross = max(self.cross_track_errors, default=0.0)
        min_clearance = min(self.clearances, default=0.0)
        average_speed = (
            sum(self.speeds) / len(self.speeds) if self.speeds else 0.0
        )
        goal_error = final_pose.position.distance_to(final_goal)
        odom_drift = final_pose.position.distance_to(final_odom.position)
        route_length = sum(
            self.route[index].distance_to(self.route[index + 1])
            for index in range(len(self.route) - 1)
        )
        geographic_progress = (
            max(0.0, min(1.0, 1.0 - goal_error / route_length))
            if route_length > 1e-9 and len(self.route) == 2
            else 0.0
        )
        progress = max(mission_progress, geographic_progress)

        return {
            "completed": bool(completed),
            "collisions": self.collisions,
            "min_clearance_m": round(min_clearance, 4),
            "goal_error_m": round(goal_error, 4),
            "mission_time_s": (
                round(completed_at, 3) if completed_at is not None else None
            ),
            "sim_time_s": round(sim_time_s, 3),
            "path_length_m": round(path_length, 3),
            "max_speed_mps": round(max(self.speeds, default=0.0), 3),
            "average_speed_mps": round(average_speed, 3),
            "cross_track_rmse_m": round(rmse, 4),
            "max_cross_track_m": round(max_cross, 4),
            "odom_drift_m": round(odom_drift, 4),
            "mission_progress": round(progress, 4),
            "safety_interventions": safety_interventions,
            "sensor_timeout_count": sensor_timeout_count,
            "slip_detected": bool(slip_detected),
            "localization_jump_detected": bool(localization_jump_detected),
            "estop_response_ms": (
                round(estop_response_ms, 2) if estop_response_ms is not None else None
            ),
            "estop_stop_time_ms": (
                round(estop_stop_time_ms, 2)
                if estop_stop_time_ms is not None
                else None
            ),
            "stopping_distance_m": (
                round(stopping_distance_m, 4)
                if stopping_distance_m is not None
                else None
            ),
            "faults_injected": fault_count,
        }
