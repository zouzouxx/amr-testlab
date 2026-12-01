"""Typed domain model shared by the simulator, oracles and report layer."""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from .geometry import Pose, Vec2

ThresholdValue = bool | int | float


@dataclass(frozen=True, slots=True)
class DriveCommand:
    linear: float = 0.0
    angular: float = 0.0

    @classmethod
    def stop(cls) -> DriveCommand:
        return cls(0.0, 0.0)

    def clipped(self, max_linear: float, max_reverse: float, max_angular: float) -> DriveCommand:
        return DriveCommand(
            linear=max(-max_reverse, min(max_linear, self.linear)),
            angular=max(-max_angular, min(max_angular, self.angular)),
        )


@dataclass(frozen=True, slots=True)
class RobotSpec:
    radius: float = 0.30
    wheel_separation: float = 0.50
    max_linear: float = 1.20
    max_reverse: float = 0.20
    max_accel: float = 1.20
    max_decel: float = 2.60
    emergency_decel: float = 4.00
    max_angular: float = 1.80
    max_angular_accel: float = 4.50
    lidar_beams: int = 180
    lidar_range: float = 8.0
    lidar_noise: float = 0.004
    encoder_noise: float = 0.006


@dataclass(frozen=True, slots=True)
class LidarScan:
    stamp: float
    angle_min: float
    angle_increment: float
    ranges: tuple[float, ...]

    def front_min(self, half_angle_rad: float, max_range: float | None = None) -> float:
        """Minimum range inside a forward cone. Missing returns are ignored."""
        limit = max_range if max_range is not None else float("inf")
        best = float("inf")
        for index, distance in enumerate(self.ranges):
            if distance >= limit or not math.isfinite(distance):
                continue
            angle = self.angle_min + index * self.angle_increment
            # The cone is centred on the robot's +x axis.
            if abs(math.atan2(math.sin(angle), math.cos(angle))) <= half_angle_rad:
                best = min(best, distance)
        return best


@dataclass(frozen=True, slots=True)
class CircleObstacle:
    x: float
    y: float
    radius: float
    label: str = "obstacle"

    @property
    def center(self) -> Vec2:
        return Vec2(self.x, self.y)


@dataclass(frozen=True, slots=True)
class RectObstacle:
    x: float
    y: float
    width: float
    height: float
    label: str = "obstacle"


@dataclass(frozen=True, slots=True)
class MovingObstacleSpec:
    label: str
    radius: float
    path: tuple[Vec2, ...]
    speed: float
    start_s: float = 0.0
    loop: str = "pingpong"  # pingpong | once | loop


@dataclass(frozen=True, slots=True)
class MapSpec:
    width: float
    height: float
    obstacles: tuple[RectObstacle | CircleObstacle, ...] = ()
    moving_obstacles: tuple[MovingObstacleSpec, ...] = ()

    def snapshot(self) -> dict[str, Any]:
        static: list[dict[str, Any]] = []
        for obstacle in self.obstacles:
            if isinstance(obstacle, RectObstacle):
                static.append(
                    {
                        "type": "rect",
                        "x": obstacle.x,
                        "y": obstacle.y,
                        "width": obstacle.width,
                        "height": obstacle.height,
                        "label": obstacle.label,
                    }
                )
            else:
                static.append(
                    {
                        "type": "circle",
                        "x": obstacle.x,
                        "y": obstacle.y,
                        "radius": obstacle.radius,
                        "label": obstacle.label,
                    }
                )
        return {
            "width": self.width,
            "height": self.height,
            "obstacles": static,
            "moving_obstacles": [
                {
                    "label": item.label,
                    "radius": item.radius,
                    "path": [[point.x, point.y] for point in item.path],
                    "speed": item.speed,
                    "start_s": item.start_s,
                    "loop": item.loop,
                }
                for item in self.moving_obstacles
            ],
        }


@dataclass(frozen=True, slots=True)
class FaultSpec:
    kind: str
    start_s: float
    duration_s: float
    params: dict[str, Any] = field(default_factory=dict)

    @property
    def end_s(self) -> float:
        return self.start_s + self.duration_s

    def label(self) -> str:
        details = ", ".join(f"{key}={value}" for key, value in sorted(self.params.items()))
        return f"{self.kind}({details})" if details else self.kind


@dataclass(frozen=True, slots=True)
class ActionSpec:
    at_s: float
    kind: str
    params: dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True, slots=True)
class Scenario:
    name: str
    description: str
    tags: tuple[str, ...]
    seed: int
    duration_s: float
    map: MapSpec
    start: Pose
    waypoints: tuple[Vec2, ...]
    goal_tolerance: float
    thresholds: dict[str, ThresholdValue]
    robot_spec: RobotSpec = field(default_factory=RobotSpec)
    faults: tuple[FaultSpec, ...] = ()
    actions: tuple[ActionSpec, ...] = ()
    source: str = ""

    @property
    def route(self) -> tuple[Vec2, ...]:
        return (self.start.position, *self.waypoints)

    @property
    def final_goal(self) -> Vec2:
        return self.waypoints[-1]

    def snapshot(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "description": self.description,
            "tags": list(self.tags),
            "seed": self.seed,
            "duration_s": self.duration_s,
            "start": [self.start.x, self.start.y, self.start.theta],
            "waypoints": [[point.x, point.y] for point in self.waypoints],
            "goal_tolerance": self.goal_tolerance,
            "thresholds": dict(self.thresholds),
            "robot_spec": asdict(self.robot_spec),
            "map": self.map.snapshot(),
            "faults": [
                {
                    "kind": fault.kind,
                    "start_s": fault.start_s,
                    "duration_s": fault.duration_s,
                    "params": fault.params,
                }
                for fault in self.faults
            ],
            "actions": [
                {"at_s": action.at_s, "kind": action.kind, "params": action.params}
                for action in self.actions
            ],
        }


@dataclass(frozen=True, slots=True)
class CheckResult:
    name: str
    passed: bool
    actual: Any
    comparator: str
    expected: Any
    message: str

    def as_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "passed": self.passed,
            "actual": self.actual,
            "comparator": self.comparator,
            "expected": self.expected,
            "message": self.message,
        }


@dataclass(slots=True)
class RunResult:
    scenario: str
    description: str
    tags: list[str]
    seed: int
    status: str
    started_at: str
    sim_time_s: float
    wall_time_s: float
    completed: bool
    metrics: dict[str, Any]
    checks: list[CheckResult]
    events: list[dict[str, Any]]
    trajectory: list[list[float]]
    speed_profile: list[list[float]]
    scenario_snapshot: dict[str, Any]
    error: str | None = None
    schema_version: int = 1

    @property
    def passed(self) -> bool:
        return self.status == "passed" and all(check.passed for check in self.checks)

    @property
    def failed_checks(self) -> list[CheckResult]:
        return [check for check in self.checks if not check.passed]

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema_version": self.schema_version,
            "scenario": self.scenario,
            "description": self.description,
            "tags": self.tags,
            "seed": self.seed,
            "status": self.status,
            "started_at": self.started_at,
            "sim_time_s": round(self.sim_time_s, 3),
            "wall_time_s": round(self.wall_time_s, 3),
            "completed": self.completed,
            "metrics": self.metrics,
            "checks": [check.as_dict() for check in self.checks],
            "events": self.events,
            "trajectory": self.trajectory,
            "speed_profile": self.speed_profile,
            "scenario_snapshot": self.scenario_snapshot,
            "error": self.error,
        }

    def write(self, directory: Path) -> Path:
        directory.mkdir(parents=True, exist_ok=True)
        self.started_at = self.started_at or datetime.now(timezone.utc).isoformat()
        path = directory / "result.json"
        path.write_text(
            json.dumps(self.to_dict(), ensure_ascii=False, indent=2),
            encoding="utf-8",
        )
        return path
