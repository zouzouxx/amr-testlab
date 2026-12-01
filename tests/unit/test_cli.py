from __future__ import annotations

from pathlib import Path

from amr_testlab.cli import main

SCENARIO_DIR = Path(__file__).resolve().parents[2] / "scenarios"


def test_cli_list_prints_scenarios(capsys) -> None:
    assert main(["list", "--scenarios", str(SCENARIO_DIR)]) == 0
    output = capsys.readouterr().out
    assert "smoke_startup" in output
    assert "11 scenarios" in output


def test_cli_run_writes_selected_report_only(scratch: Path, capsys) -> None:
    artifacts = scratch / "artifacts"
    code = main(
        [
            "run",
            "--scenarios",
            str(SCENARIO_DIR),
            "--artifacts",
            str(artifacts),
            "--scenario",
            "smoke_startup",
        ]
    )
    assert code == 0
    report = (artifacts / "report.html").read_text(encoding="utf-8")
    assert report.count("<article") == 1
    assert "smoke_startup" in report
    assert "square_patrol" not in report
    assert (artifacts / "runs" / "smoke_startup" / "result.json").exists()
    assert "1/1 scenarios passed" in capsys.readouterr().out
