from __future__ import annotations

import json
from pathlib import Path

import pytest

from amr_testlab.loader import load_scenarios
from amr_testlab.simulator import run_scenario

SCENARIO_DIR = Path(__file__).resolve().parents[2] / "scenarios"
SCENARIOS = load_scenarios(SCENARIO_DIR)


def _marks(scenario):
    return [getattr(pytest.mark, tag) for tag in scenario.tags]


@pytest.mark.parametrize(
    "scenario",
    [pytest.param(scenario, id=scenario.name, marks=_marks(scenario)) for scenario in SCENARIOS],
)
def test_scenario_passes(scenario, artifact_root: Path) -> None:
    result = run_scenario(scenario, artifact_root / scenario.name)
    if result.error:
        pytest.fail(f"场景执行异常:\n{result.error}")
    failed = "\n".join(check.message for check in result.failed_checks)
    assert result.status == "passed", f"{scenario.name} 未通过:\n{failed}"


def test_result_artifact_has_auditable_fields(artifact_root: Path) -> None:
    scenario = SCENARIOS[0]
    result = run_scenario(scenario, artifact_root / scenario.name)
    data = json.loads((artifact_root / scenario.name / "result.json").read_text(encoding="utf-8"))
    assert data["scenario"] == scenario.name
    assert data["seed"] == scenario.seed
    assert isinstance(data["checks"], list) and data["checks"]
    assert isinstance(data["trajectory"], list) and len(data["trajectory"]) > 10
    assert data["metrics"]["collisions"] == result.metrics["collisions"]
    assert data["status"] in {"passed", "failed", "error"}
