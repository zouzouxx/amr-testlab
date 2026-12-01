from __future__ import annotations

from pathlib import Path

import pytest

from amr_testlab.loader import ScenarioError, load_scenario, load_scenarios, select_scenarios

SCENARIO_DIR = Path(__file__).resolve().parents[2] / "scenarios"


def test_loads_all_scenarios() -> None:
    scenarios = load_scenarios(SCENARIO_DIR)
    assert len(scenarios) == 11
    names = {scenario.name for scenario in scenarios}
    assert {"smoke_startup", "emergency_stop", "wheel_slip"} <= names
    wheel = next(scenario for scenario in scenarios if scenario.name == "wheel_slip")
    assert wheel.faults[0].kind == "wheel_slip"
    assert wheel.faults[0].params["factor"] == pytest.approx(0.45)


def test_select_by_tag_and_name() -> None:
    scenarios = load_scenarios(SCENARIO_DIR)
    faults = select_scenarios(scenarios, tags=["fault"])
    assert {scenario.name for scenario in faults} == {
        "lidar_dropout",
        "command_latency",
        "localization_jump",
        "wheel_slip",
    }
    only = select_scenarios(scenarios, names=["smoke_startup"])
    assert len(only) == 1


def _write_scenario(scratch: Path, body: str) -> Path:
    path = scratch / "scenario.yaml"
    path.write_text(body, encoding="utf-8")
    return path


MINIMAL = """
name: test_case
description: test
tags: [smoke]
seed: 1
duration_s: 10
map:
  width: 10
  height: 6
robot:
  start: [1, 1, 0]
mission:
  waypoints:
    - [5, 1]
thresholds:
  require_completed: true
"""


def test_unknown_threshold_is_rejected(scratch: Path) -> None:
    path = _write_scenario(scratch, MINIMAL + "  made_up_metric: 1\n")
    with pytest.raises(ScenarioError, match="未知阈值"):
        load_scenario(path)


def test_missing_waypoints_is_rejected(scratch: Path) -> None:
    body = MINIMAL.replace("  waypoints:\n    - [5, 1]\n", "")
    with pytest.raises(ScenarioError, match="mission"):
        load_scenario(_write_scenario(scratch, body))


def test_unknown_field_is_rejected(scratch: Path) -> None:
    path = _write_scenario(scratch, MINIMAL + "unexpected: true\n")
    with pytest.raises(ScenarioError, match="未知字段"):
        load_scenario(path)


def test_fault_parameters_are_validated(scratch: Path) -> None:
    body = MINIMAL + """
faults:
  - type: wheel_slip
    start_s: 1
    duration_s: 2
    factor: 1.5
"""
    with pytest.raises(ScenarioError, match="factor"):
        load_scenario(_write_scenario(scratch, body))
