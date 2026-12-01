"""Small, dependency-free 2-D geometry helpers used by the simulator.

The functions in this module are deliberately kept pure and side-effect free:
they are the easiest part of the stack to unit-test, and they are shared by the
world model, the metrics collector and the report renderer.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

EPS = 1e-9


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def wrap_angle(angle: float) -> float:
    """Wrap an angle to the half-open interval [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def angle_diff(target: float, current: float) -> float:
    """Shortest signed rotation from ``current`` to ``target``."""
    return wrap_angle(target - current)


@dataclass(frozen=True, slots=True)
class Vec2:
    x: float
    y: float

    def __add__(self, other: Vec2) -> Vec2:
        return Vec2(self.x + other.x, self.y + other.y)

    def __sub__(self, other: Vec2) -> Vec2:
        return Vec2(self.x - other.x, self.y - other.y)

    def __mul__(self, scalar: float) -> Vec2:
        return Vec2(self.x * scalar, self.y * scalar)

    __rmul__ = __mul__

    def __truediv__(self, scalar: float) -> Vec2:
        return Vec2(self.x / scalar, self.y / scalar)

    def dot(self, other: Vec2) -> float:
        return self.x * other.x + self.y * other.y

    def cross(self, other: Vec2) -> float:
        return self.x * other.y - self.y * other.x

    @property
    def norm(self) -> float:
        return math.hypot(self.x, self.y)

    def normalized(self) -> Vec2:
        length = self.norm
        if length < EPS:
            return Vec2(0.0, 0.0)
        return Vec2(self.x / length, self.y / length)

    def distance_to(self, other: Vec2) -> float:
        return math.hypot(self.x - other.x, self.y - other.y)

    def rotated(self, angle: float) -> Vec2:
        c, s = math.cos(angle), math.sin(angle)
        return Vec2(self.x * c - self.y * s, self.x * s + self.y * c)

    def as_tuple(self) -> tuple[float, float]:
        return (self.x, self.y)


@dataclass(frozen=True, slots=True)
class Pose:
    x: float
    y: float
    theta: float = 0.0

    @property
    def position(self) -> Vec2:
        return Vec2(self.x, self.y)

    def moved(self, distance: float, angle: float | None = None) -> Pose:
        heading = self.theta if angle is None else angle
        return Pose(
            self.x + distance * math.cos(heading),
            self.y + distance * math.sin(heading),
            self.theta,
        )


def point_to_segment(point: Vec2, start: Vec2, end: Vec2) -> tuple[float, Vec2]:
    """Return ``(distance, closest_point)`` for a point and a line segment."""
    segment = end - start
    length_sq = segment.dot(segment)
    if length_sq < EPS:
        return point.distance_to(start), start
    t = clamp((point - start).dot(segment) / length_sq, 0.0, 1.0)
    closest = start + segment * t
    return point.distance_to(closest), closest


def point_to_polyline(point: Vec2, polyline: list[Vec2] | tuple[Vec2, ...]) -> float:
    if not polyline:
        return 0.0
    if len(polyline) == 1:
        return point.distance_to(polyline[0])
    return min(
        point_to_segment(point, polyline[i], polyline[i + 1])[0]
        for i in range(len(polyline) - 1)
    )


def ray_segment_distance(
    origin: Vec2,
    direction: Vec2,
    start: Vec2,
    end: Vec2,
) -> float | None:
    """Distance along a normalized ray to a segment, or ``None``.

    The segment is treated as a solid, zero-thickness wall. A ray that starts
    exactly on a wall is ignored to avoid self-intersections in the lidar.
    """
    edge = end - start
    denominator = direction.cross(edge)
    if abs(denominator) < EPS:
        return None
    offset = start - origin
    distance = offset.cross(edge) / denominator
    segment_t = offset.cross(direction) / denominator
    if distance <= 1e-6 or segment_t < 0.0 or segment_t > 1.0:
        return None
    return distance


def ray_circle_distance(
    origin: Vec2,
    direction: Vec2,
    center: Vec2,
    radius: float,
) -> float | None:
    """Distance along a normalized ray to a circle, or ``None``."""
    offset = center - origin
    projection = offset.dot(direction)
    perpendicular_sq = offset.dot(offset) - projection * projection
    radius_sq = radius * radius
    if perpendicular_sq > radius_sq:
        return None
    half_chord = math.sqrt(max(0.0, radius_sq - perpendicular_sq))
    near = projection - half_chord
    far = projection + half_chord
    if near > 1e-6:
        return near
    if far > 1e-6:
        return far
    return None


def rect_edges(x: float, y: float, width: float, height: float) -> list[tuple[Vec2, Vec2]]:
    a = Vec2(x, y)
    b = Vec2(x + width, y)
    c = Vec2(x + width, y + height)
    d = Vec2(x, y + height)
    return [(a, b), (b, c), (c, d), (d, a)]


def point_to_rect_distance(point: Vec2, x: float, y: float, width: float, height: float) -> float:
    """Signed distance from a point to an axis-aligned rectangle.

    Positive outside, zero on the edge, negative inside. The magnitude inside
    is the distance to the nearest edge, which keeps the clearance metric
    conservative for collision detection.
    """
    dx = max(x - point.x, 0.0, point.x - (x + width))
    dy = max(y - point.y, 0.0, point.y - (y + height))
    if dx > 0.0 or dy > 0.0:
        return math.hypot(dx, dy)
    return -min(
        point.x - x,
        x + width - point.x,
        point.y - y,
        y + height - point.y,
    )
