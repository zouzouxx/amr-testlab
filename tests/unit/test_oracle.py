from __future__ import annotations

from pathlib import Path

from amr_testlab.loader import load_scenario
from amr_testlab.oracle import evaluate_checks, summarise

SCENARIO_DIR = Path(__file__).resolve().parents[2] / "scenarios"


def test_collision_check_is_always_present() -> None:
    scenario = load_scenario(SCENARIO_DIR / "01_smoke_startup.yaml")
    metrics = {
        "completed": True,
        "collisions": 0,
        "min_clearance_m": 0.7,
        "goal_error_m": 0.1,
        "mission_time_s": 6.0,
        "cross_track_rmse_m": 0.01,
    }
    checks = evaluate_checks(scenario, metrics)
    assert checks[0].name == "max_collisions"
    assert checks[0].passed
    assert all(check.passed for check in checks)
    assert "全部" in summarise(checks)


def test_failed_metric_is_reported_with_context() -> None:
    scenario = load_scenario(SCENARIO_DIR / "01_smoke_startup.yaml")
    metrics = {
        "completed": False,
        "collisions": 1,
        "min_clearance_m": -0.1,
        "goal_error_m": 1.2,
        "mission_time_s": None,
        "cross_track_rmse_m": 0.4,
    }
    checks = evaluate_checks(scenario, metrics)
    failed = [check for check in checks if not check.passed]
    assert len(failed) >= 3
    assert all(check.message for check in failed)
    assert "失败" in summarise(checks)
