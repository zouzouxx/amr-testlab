"""Declarative pass/fail oracles.

A robotics test is only useful when it states what "correct" means. Every
threshold in a YAML scenario is translated into an explicit, reportable check
instead of being hidden inside an ``assert``.
"""

from __future__ import annotations

from typing import Any

from .model import CheckResult, Scenario, ThresholdValue


def _format(value: Any) -> str:
    if isinstance(value, bool):
        return "True" if value else "False"
    if isinstance(value, float):
        return f"{value:.3f}".rstrip("0").rstrip(".")
    return str(value)


def _compare(actual: Any, comparator: str, expected: Any) -> bool:
    if actual is None:
        return False
    try:
        if comparator == "==":
            return bool(actual == expected)
        if comparator == ">=":
            return float(actual) >= float(expected)
        if comparator == "<=":
            return float(actual) <= float(expected)
        if comparator == ">":
            return float(actual) > float(expected)
        if comparator == "<":
            return float(actual) < float(expected)
    except (TypeError, ValueError):
        return False
    raise ValueError(f"Unsupported comparator: {comparator}")


def _threshold(
    metrics: dict[str, Any],
    key: str,
    metric: str,
    comparator: str,
    expected: ThresholdValue,
    label: str,
) -> CheckResult:
    actual = metrics.get(metric)
    if actual is None:
        passed = False
        message = f"{label}：未记录到指标 {metric}"
    else:
        passed = _compare(actual, comparator, expected)
        message = (
            f"{label}：实际 {_format(actual)}，要求 {comparator} {_format(expected)}"
        )
    return CheckResult(
        name=key,
        passed=passed,
        actual=actual,
        comparator=comparator,
        expected=expected,
        message=message,
    )


THRESHOLD_MAP: dict[str, tuple[str, str, str]] = {
    "require_completed": ("completed", "==", "任务完成"),
    "max_collisions": ("collisions", "<=", "碰撞次数"),
    "min_clearance_m": ("min_clearance_m", ">=", "最小安全间隙"),
    "max_goal_error_m": ("goal_error_m", "<=", "终点误差"),
    "max_mission_time_s": ("mission_time_s", "<=", "任务耗时"),
    "max_cross_track_rmse_m": ("cross_track_rmse_m", "<=", "横向误差 RMSE"),
    "max_cross_track_m": ("max_cross_track_m", "<=", "最大横向误差"),
    "max_odom_drift_m": ("odom_drift_m", "<=", "里程计漂移"),
    "max_estop_response_ms": ("estop_response_ms", "<=", "急停响应时间"),
    "max_stop_time_ms": ("estop_stop_time_ms", "<=", "急停停车时间"),
    "max_stopping_distance_m": ("stopping_distance_m", "<=", "急停制动距离"),
    "max_safety_interventions": ("safety_interventions", "<=", "安全介入次数"),
    "require_sensor_timeout": ("sensor_timeout_count", ">=", "雷达超时检测"),
    "require_slip_detected": ("slip_detected", "==", "打滑检测"),
    "require_localization_jump_detected": (
        "localization_jump_detected",
        "==",
        "定位跳变检测",
    ),
    "min_mission_progress": ("mission_progress", ">=", "任务进度"),
}


def evaluate_checks(scenario: Scenario, metrics: dict[str, Any]) -> list[CheckResult]:
    checks: list[CheckResult] = []

    # Collision is a non-negotiable safety invariant for every scenario.
    collision_expected = scenario.thresholds.get("max_collisions", 0)
    checks.append(
        _threshold(
            metrics,
            "max_collisions",
            "collisions",
            "<=",
            collision_expected,
            "无碰撞",
        )
    )

    for key, expected in scenario.thresholds.items():
        if key == "max_collisions":
            continue
        if key not in THRESHOLD_MAP:
            raise ValueError(f"Unknown threshold '{key}' in scenario '{scenario.name}'")
        metric, comparator, label = THRESHOLD_MAP[key]
        checks.append(
            _threshold(metrics, key, metric, comparator, expected, label)
        )
    return checks


def summarise(checks: list[CheckResult]) -> str:
    failed = [check for check in checks if not check.passed]
    if not failed:
        return f"全部 {len(checks)} 项断言通过"
    return f"{len(failed)}/{len(checks)} 项断言失败：" + "; ".join(
        check.message for check in failed
    )
