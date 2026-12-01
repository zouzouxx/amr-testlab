from __future__ import annotations

import math

import pytest

from amr_testlab.controller import Mission, NavigationController
from amr_testlab.geometry import Pose, Vec2
from amr_testlab.model import LidarScan, RobotSpec


def _scan_with_front(distance: float, beam_index: int = 90) -> LidarScan:
    ranges = [8.0] * 180
    ranges[beam_index] = distance
    return LidarScan(0.0, -math.pi, 2 * math.pi / 180, tuple(ranges))


def test_controller_drives_towards_a_forward_target() -> None:
    controller = NavigationController(RobotSpec())
    command = controller.compute(Pose(0, 0, 0), None, Vec2(5, 0))
    assert command.linear > 0.5
    assert abs(command.angular) < 0.05


def test_controller_rotates_in_place_for_target_behind() -> None:
    controller = NavigationController(RobotSpec())
    command = controller.compute(Pose(0, 0, 0), None, Vec2(-2, 0))
    assert command.linear == pytest.approx(0.0)
    assert abs(command.angular) == pytest.approx(RobotSpec().max_angular)


def test_controller_stops_for_close_front_obstacle() -> None:
    controller = NavigationController(RobotSpec())
    command = controller.compute(
        Pose(0, 0, 0), _scan_with_front(0.4), Vec2(5, 0), current_speed=1.0
    )
    assert command.linear == pytest.approx(0.0)


def test_controller_ignores_side_wall_outside_forward_cone() -> None:
    controller = NavigationController(RobotSpec())
    # 45 degrees to the left, 0.6 m away: a corridor wall, not a front hazard.
    command = controller.compute(
        Pose(0, 0, 0), _scan_with_front(0.6, beam_index=112), Vec2(5, 0)
    )
    assert command.linear > 0.3


def test_mission_advances_and_completes() -> None:
    mission = Mission((Vec2(1, 0), Vec2(2, 0)), tolerance=0.2)
    assert not mission.update(Pose(0, 0, 0), 0.0)
    assert not mission.update(Pose(0.95, 0, 0), 1.0)
    assert mission.index == 1
    assert mission.progress == pytest.approx(0.5)
    assert mission.update(Pose(1.95, 0, 0), 2.0)
    assert mission.completed
    assert mission.completed_at == pytest.approx(2.0)
