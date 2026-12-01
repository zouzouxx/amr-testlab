from __future__ import annotations

import pytest

from amr_testlab.geometry import Pose
from amr_testlab.safety import SafetyMonitor


def _update(monitor: SafetyMonitor, t: float, odom: Pose, gyro: float = 0.0, scan_time: float = 0.0, estop: bool = False):
    return monitor.update(
        time_s=t,
        odom=odom,
        gyro_z=gyro,
        scan_time_s=scan_time,
        estop_requested=estop,
        speed=1.0,
        dt=0.1,
    )


def test_sensor_timeout_triggers_controlled_stop() -> None:
    monitor = SafetyMonitor()
    _update(monitor, 0.0, Pose(0, 0, 0))
    decision = _update(monitor, 0.5, Pose(0, 0, 0))
    assert decision.stop
    assert "LIDAR_TIMEOUT" in decision.reasons
    assert monitor.sensor_timeout_count == 1


def test_estop_is_emergency() -> None:
    monitor = SafetyMonitor()
    decision = _update(monitor, 0.0, Pose(0, 0, 0), estop=True)
    assert decision.stop
    assert decision.emergency
    assert "EMERGENCY_STOP" in decision.reasons


def test_localization_jump_latches_stop() -> None:
    monitor = SafetyMonitor()
    _update(monitor, 0.0, Pose(0, 0, 0))
    decision = _update(monitor, 0.1, Pose(1.0, 0, 0))
    assert decision.stop
    assert "LOCALIZATION_JUMP" in decision.reasons
    assert monitor.localization_jump_detected
    later = _update(monitor, 0.2, Pose(1.0, 0, 0))
    assert later.stop
    assert "LOCALIZATION_JUMP" in later.reasons


def test_wheel_slip_detected_from_odom_imu_mismatch() -> None:
    monitor = SafetyMonitor()
    for index in range(8):
        decision = _update(
            monitor,
            index * 0.1,
            Pose(0, 0, 0.2 * index),
            gyro=0.0,
        )
    assert monitor.slip_detected
    assert decision.stop
    assert "WHEEL_SLIP" in decision.reasons
