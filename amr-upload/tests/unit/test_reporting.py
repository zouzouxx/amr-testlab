from __future__ import annotations

from pathlib import Path

from amr_testlab.loader import load_scenario
from amr_testlab.reporting import build_report, discover_results, load_results
from amr_testlab.simulator import run_scenario

SCENARIO_DIR = Path(__file__).resolve().parents[2] / "scenarios"


def test_report_is_self_contained_and_renders_scenario(scratch: Path) -> None:
    scenario = load_scenario(SCENARIO_DIR / "01_smoke_startup.yaml")
    result = run_scenario(scenario, scratch / "runs" / scenario.name)
    assert result.status == "passed"

    paths = discover_results(scratch / "runs")
    report = build_report(load_results(paths), scratch / "report.html")
    text = report.read_text(encoding="utf-8")

    assert "<!DOCTYPE html>" in text
    assert "smoke_startup" in text
    assert text.count("<article") == 1
    assert "http://" not in text
    assert "https://" not in text
    assert "report.html" in text
    assert (scratch / "summary.json").exists()
