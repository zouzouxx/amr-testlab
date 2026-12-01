"""Static map, moving obstacles and a deterministic 2-D lidar model."""

from __future__ import annotations

import math
import random
from dataclasses import dataclass

from .geometry import (
    Vec2,
    point_to_rect_distance,
    ray_circle_distance,
    ray_segment_distance,
    rect_edges,
)
from .model import CircleObstacle, LidarScan, MapSpec, MovingObstacleSpec, RectObstacle, RobotSpec


@dataclass(frozen=True, slots=True)
class DynamicCircle:
    x: float
    y: float
    radius: float
    label: str


class World:
    """A bounded rectangular world with convex and circular obstacles."""

    def __init__(self, map_spec: MapSpec) -> None:
        self.map = map_spec
        self.width = map_spec.width
        self.height = map_spec.height
        self._segments: list[tuple[float, float, float, float]] = [
            (0.0, 0.0, self.width, 0.0),
            (self.width, 0.0, self.width, self.height),
            (self.width, self.height, 0.0, self.height),
            (0.0, self.height, 0.0, 0.0),
        ]
        self._rects: list[RectObstacle] = []
        self._circles: list[CircleObstacle] = []
        for obstacle in map_spec.obstacles:
            if isinstance(obstacle, RectObstacle):
                self._rects.append(obstacle)
                for start, end in rect_edges(
                    obstacle.x, obstacle.y, obstacle.width, obstacle.height
                ):
                    self._segments.append((start.x, start.y, end.x, end.y))
            else:
                self._circles.append(obstacle)

    def _moving_position(self, spec: MovingObstacleSpec, time_s: float) -> Vec2 | None:
        elapsed = time_s - spec.start_s
        if elapsed < 0.0:
            return None
        lengths: list[float] = []
        for index in range(len(spec.path) - 1):
            lengths.append(spec.path[index].distance_to(spec.path[index + 1]))
        total = sum(lengths)
        if total <= 1e-9:
            return spec.path[0]

        travelled = spec.speed * elapsed
        if spec.loop == "once":
            travelled = min(travelled, total)
        elif spec.loop == "pingpong":
            cycle = 2.0 * total
            position = travelled % cycle
            travelled = position if position <= total else cycle - position
        else:
            travelled = travelled % total

        remaining = travelled
        for index, length in enumerate(lengths):
            if remaining <= length or index == len(lengths) - 1:
                fraction = 0.0 if length <= 1e-9 else min(1.0, remaining / length)
                start = spec.path[index]
                end = spec.path[index + 1]
                return start + (end - start) * fraction
            remaining -= length
        return spec.path[-1]

    def moving_obstacles_at(self, time_s: float) -> list[DynamicCircle]:
        result: list[DynamicCircle] = []
        for spec in self.map.moving_obstacles:
            position = self._moving_position(spec, time_s)
            if position is not None:
                result.append(DynamicCircle(position.x, position.y, spec.radius, spec.label))
        return result

    def raycast(
        self,
        origin: Vec2,
        angle: float,
        max_range: float,
        time_s: float,
    ) -> float:
        direction = Vec2(math.cos(angle), math.sin(angle))
        best = max_range
        ox, oy = origin.x, origin.y
        for ax, ay, bx, by in self._segments:
            distance = ray_segment_distance(
                origin,
                direction,
                Vec2(ax, ay),
                Vec2(bx, by),
            )
            if distance is not None and distance < best:
                best = distance
        for obstacle in self._circles:
            distance = ray_circle_distance(
                origin, direction, obstacle.center, obstacle.radius
            )
            if distance is not None and distance < best:
                best = distance
        for obstacle in self.moving_obstacles_at(time_s):
            distance = ray_circle_distance(
                origin,
                direction,
                Vec2(obstacle.x, obstacle.y),
                obstacle.radius,
            )
            if distance is not None and distance < best:
                best = distance
        return best

    def scan(
        self,
        origin: Vec2,
        robot_spec: RobotSpec,
        time_s: float,
        rng: random.Random,
    ) -> LidarScan:
        beams = robot_spec.lidar_beams
        increment = 2.0 * math.pi / beams
        angle_min = -math.pi
        ranges: list[float] = []
        for index in range(beams):
            angle = angle_min + index * increment
            distance = self.raycast(origin, angle, robot_spec.lidar_range, time_s)
            if distance < robot_spec.lidar_range:
                distance = max(
                    0.02,
                    min(
                        robot_spec.lidar_range,
                        distance + rng.gauss(0.0, robot_spec.lidar_noise),
                    ),
                )
            ranges.append(distance)
        return LidarScan(
            stamp=time_s,
            angle_min=angle_min,
            angle_increment=increment,
            ranges=tuple(ranges),
        )

    def clearance(self, point: Vec2, robot_radius: float, time_s: float) -> float:
        """Free distance between the robot body and the nearest solid object.

        Negative values mean the body overlaps an obstacle. The value is
        clamped by the outer walls as well as all internal geometry.
        """
        nearest = min(
            point.x - robot_radius,
            self.width - point.x - robot_radius,
            point.y - robot_radius,
            self.height - point.y - robot_radius,
        )
        for rect in self._rects:
            distance = point_to_rect_distance(
                point, rect.x, rect.y, rect.width, rect.height
            ) - robot_radius
            nearest = min(nearest, distance)
        for circle in self._circles:
            distance = point.distance_to(circle.center) - circle.radius - robot_radius
            nearest = min(nearest, distance)
        for circle in self.moving_obstacles_at(time_s):
            distance = (
                point.distance_to(Vec2(circle.x, circle.y))
                - circle.radius
                - robot_radius
            )
            nearest = min(nearest, distance)
        return nearest

    def collides(self, point: Vec2, robot_radius: float, time_s: float) -> bool:
        return self.clearance(point, robot_radius, time_s) < 0.0

    def obstacle_snapshot(self, time_s: float = 0.0) -> dict:
        data = self.map.snapshot()
        data["moving_at_start"] = [
            {"x": circle.x, "y": circle.y, "radius": circle.radius, "label": circle.label}
            for circle in self.moving_obstacles_at(time_s)
        ]
        return data
