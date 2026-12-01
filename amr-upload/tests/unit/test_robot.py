from __future__ import annotations

import math
import random

import pytest

from amr_testlab.geometry import Pose
from amr_testlab.model import DriveCommand, RobotSpec
from amr_testlab.robot import DifferentialDriveRobot, integrate_pose


def _robot() -> DifferentialDriveRobot:
    return DifferentialDriveRobot(Pose(0, 0, 0), RobotSpec(), random.Random(1))


def test_straight_drive_rate_limit_and_odometry() -> None:
    robot = _robot()
    robot.command(DriveCommand(1.0, 0.0))
    for _ in range(100):
        robot.step(0.02)
    assert robot.actual_linear == pytest.approx(1.0, abs=0.05)
    assert robot.pose.x == pytest.approx(robot.odom.x, abs=0.05)
    assert robot.pose.y == pytest.approx(0.0, abs=0.01)


def test_slip_creates_odometry_drift_and_imu_mismatch() -> None:
    robot = _robot()
    robot.command(DriveCommand(1.0, 0.0))
    for _ in range(100):
        robot.step(0.02, traction_left=0.5, traction_right=1.0)
    assert robot.actual_angular > 0.05
    assert robot.odom.x > robot.pose.x + 0.1
    assert abs(robot.gyro_z) > 0.1


def test_emergency_brake_stops_and_reports_distance() -> None:
    robot = _robot()
    robot.command(DriveCommand(1.2, 0.0))
    for _ in range(100):
        robot.step(0.02)
    robot.brake()
    start = robot.pose.position
    for _ in range(200):
        robot.step(0.02)
    assert robot.is_stopped
    assert robot.pose.position.distance_to(start) < 0.35


def test_integrate_pose_arc() -> None:
    pose = integrate_pose(Pose(0, 0, 0), 1.0, 1.0, 1.0)
    assert pose.x == pytest.approx(math.sin(1.0))
    assert pose.y == pytest.approx(1.0 - math.cos(1.0))
    assert pose.theta == pytest.approx(1.0)
