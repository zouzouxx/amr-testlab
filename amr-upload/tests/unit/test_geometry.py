from __future__ import annotations

import math

import pytest

from amr_testlab.geometry import (
    Pose,
    Vec2,
    angle_diff,
    point_to_polyline,
    point_to_rect_distance,
    point_to_segment,
    ray_circle_distance,
    ray_segment_distance,
    wrap_angle,
)


def test_wrap_angle_interval() -> None:
    assert wrap_angle(math.pi) == pytest.approx(-math.pi)
    assert wrap_angle(3 * math.pi / 2) == pytest.approx(-math.pi / 2)
    assert angle_diff(-math.pi + 0.1, math.pi - 0.1) == pytest.approx(0.2)


def test_vec2_operations() -> None:
    a = Vec2(3.0, 4.0)
    assert a.norm == pytest.approx(5.0)
    assert a.normalized() == pytest.approx(Vec2(0.6, 0.8))
    rotated = a.rotated(math.pi / 2)
    assert rotated.x == pytest.approx(-4.0)
    assert rotated.y == pytest.approx(3.0)
    assert Vec2(0.0, 0.0).normalized() == Vec2(0.0, 0.0)


def test_point_to_segment_projection_and_clamping() -> None:
    distance, closest = point_to_segment(Vec2(0, 0), Vec2(1, -1), Vec2(1, 1))
    assert distance == pytest.approx(1.0)
    assert closest == pytest.approx(Vec2(1.0, 0.0))
    assert point_to_segment(Vec2(-1, 0), Vec2(1, -1), Vec2(1, 1))[0] == pytest.approx(2.0)


def test_ray_segment_hit_and_miss() -> None:
    origin = Vec2(0.0, 0.0)
    direction = Vec2(1.0, 0.0)
    assert ray_segment_distance(origin, direction, Vec2(5, -1), Vec2(5, 1)) == pytest.approx(5.0)
    assert ray_segment_distance(origin, direction, Vec2(5, 1), Vec2(5, 2)) is None
    assert ray_segment_distance(origin, direction, Vec2(-1, -1), Vec2(-1, 1)) is None


def test_ray_circle_near_intersection() -> None:
    distance = ray_circle_distance(
        Vec2(0, 0), Vec2(1, 0), Vec2(5.0, 0.2), 0.5
    )
    assert distance == pytest.approx(5.0 - math.sqrt(0.25 - 0.04))
    assert ray_circle_distance(Vec2(0, 0), Vec2(1, 0), Vec2(5, 1), 0.5) is None


def test_point_to_rect_signed_distance() -> None:
    assert point_to_rect_distance(Vec2(-1, 0), 0, 0, 2, 2) == pytest.approx(1.0)
    assert point_to_rect_distance(Vec2(1, 1), 0, 0, 2, 2) == pytest.approx(-1.0)


def test_polyline_distance_and_pose() -> None:
    assert point_to_polyline(Vec2(2, 1), [Vec2(0, 0), Vec2(4, 0)]) == pytest.approx(1.0)
    assert Pose(0, 0, 0).moved(2.0).x == pytest.approx(2.0)
    assert Pose(0, 0, math.pi / 2).moved(2.0).y == pytest.approx(2.0)
