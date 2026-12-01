from __future__ import annotations

from amr_testlab.faults import ActionScheduler, FaultManager
from amr_testlab.model import ActionSpec, FaultSpec


def test_lidar_dropout_window() -> None:
    events: list[dict] = []
    manager = FaultManager(
        (FaultSpec("lidar_dropout", 2.0, 0.5),),
        events,
    )
    assert manager.update(1.9).lidar_available
    assert not manager.update(2.0).lidar_available
    assert not manager.update(2.49).lidar_available
    assert manager.update(2.5).lidar_available
    assert [event["type"] for event in events] == ["fault_start", "fault_end"]


def test_latency_and_wheel_slip_effects() -> None:
    manager = FaultManager(
        (
            FaultSpec("command_latency", 0.0, 10.0, {"latency_ms": 150}),
            FaultSpec("wheel_slip", 1.0, 2.0, {"wheel": "left", "factor": 0.45}),
        ),
        [],
    )
    normal = manager.update(0.5)
    assert normal.command_latency_s == 0.15
    assert normal.traction_left == 1.0

    slipping = manager.update(1.5)
    assert slipping.traction_left == 0.45
    assert slipping.traction_right == 1.0


def test_actions_fire_in_time_order_once() -> None:
    scheduler = ActionScheduler(
        (
            ActionSpec(5.0, "emergency_stop"),
            ActionSpec(2.0, "odom_jump", {"dx": 1.0, "dy": 0.0}),
        )
    )
    assert [action.kind for action in scheduler.due(1.0)] == []
    assert [action.kind for action in scheduler.due(2.0)] == ["odom_jump"]
    assert [action.kind for action in scheduler.due(4.0)] == []
    assert [action.kind for action in scheduler.due(5.0)] == ["emergency_stop"]
    assert scheduler.fired_all
