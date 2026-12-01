"""Command-line entry point for AMR TestLab."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from .loader import ScenarioError, load_scenarios, select_scenarios
from .reporting import build_report, discover_results, load_results
from .simulator import SimulationOptions, run_scenario

PROFILES = ("all", "smoke", "regression", "fault", "safety", "soak")


def _project_root() -> Path:
    return Path.cwd()


def _default_scenarios() -> Path:
    local = _project_root() / "scenarios"
    if local.is_dir():
        return local
    source = Path(__file__).resolve().parents[2] / "scenarios"
    return source


def _configure_stdout() -> None:
    try:
        sys.stdout.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    except (AttributeError, OSError):
        pass


def _print_list(scenarios) -> None:
    print(f"{'SCENARIO':24} {'TAGS':28} DESCRIPTION")
    print("-" * 94)
    for scenario in scenarios:
        print(
            f"{scenario.name:24} {','.join(scenario.tags):28} "
            f"{scenario.description[:44]}"
        )
    print(f"\n{len(scenarios)} scenarios")


def _list_command(args: argparse.Namespace) -> int:
    _print_list(load_scenarios(Path(args.scenarios)))
    return 0


def _run(args: argparse.Namespace) -> int:
    scenario_dir = Path(args.scenarios)
    artifacts = Path(args.artifacts)
    try:
        scenarios = load_scenarios(scenario_dir)
        if args.profile == "all":
            selected = select_scenarios(scenarios, names=args.scenario or None)
        else:
            selected = select_scenarios(
                scenarios, names=args.scenario or None, tags=[args.profile]
            )
    except ScenarioError as exc:
        print(f"场景加载失败: {exc}", file=sys.stderr)
        return 2

    runs_dir = artifacts / "runs"
    runs_dir.mkdir(parents=True, exist_ok=True)
    print(
        f"AMR TestLab · {len(selected)} scenarios · profile={args.profile} "
        f"· artifacts={runs_dir}"
    )
    print("-" * 94)

    failures = 0
    for scenario in selected:
        target = runs_dir / scenario.name
        if target.exists():
            for old in target.glob("*"):
                if old.is_file():
                    old.unlink()
        result = run_scenario(scenario, target, SimulationOptions())
        if result.status == "passed":
            marker = "PASS"
        else:
            marker = "FAIL" if result.status == "failed" else "ERROR"
            failures += 1
        print(
            f"[{marker:5}] {scenario.name:24} "
            f"sim={result.sim_time_s:6.1f}s checks={len(result.checks):2d} "
            f"collisions={result.metrics.get('collisions', '?')}"
        )
        for check in result.failed_checks:
            print(f"         - {check.message}")
        if result.error:
            last_line = result.error.strip().splitlines()[-1]
            print(f"         ! {last_line}")

    print("-" * 94)
    print(f"{len(selected) - failures}/{len(selected)} scenarios passed")

    result_paths = [
        runs_dir / scenario.name / "result.json"
        for scenario in selected
        if (runs_dir / scenario.name / "result.json").exists()
    ]
    if result_paths:
        report_path = build_report(load_results(result_paths), artifacts / "report.html")
        print(f"HTML report: {report_path}")
    return 1 if failures else 0


def _report(args: argparse.Namespace) -> int:
    artifacts = Path(args.artifacts)
    paths = discover_results(artifacts / "runs")
    if not paths:
        print(f"没有找到运行结果: {artifacts / 'runs'}", file=sys.stderr)
        return 2
    results = load_results(paths)
    report_path = build_report(results, Path(args.out))
    print(f"已生成报告: {report_path}（{len(results)} 个场景）")
    return 0 if all(result.get("status") == "passed" for result in results) else 1


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="amr-testlab",
        description="AMR TestLab: scenario-driven automated testing for mobile robots",
    )
    subparsers = parser.add_subparsers(dest="command", required=True)

    list_parser = subparsers.add_parser("list", help="列出所有场景")
    list_parser.add_argument("--scenarios", default=str(_default_scenarios()))
    list_parser.set_defaults(func=_list_command)

    run_parser = subparsers.add_parser("run", help="运行场景并生成 HTML 报告")
    run_parser.add_argument("--scenarios", default=str(_default_scenarios()))
    run_parser.add_argument("--artifacts", default="artifacts")
    run_parser.add_argument("--profile", choices=PROFILES, default="all")
    run_parser.add_argument(
        "--scenario",
        action="append",
        default=None,
        help="只运行指定场景，可重复传入",
    )
    run_parser.set_defaults(func=_run)

    report_parser = subparsers.add_parser("report", help="从已有结果重新生成报告")
    report_parser.add_argument("--artifacts", default="artifacts")
    report_parser.add_argument("--out", default="artifacts/report.html")
    report_parser.set_defaults(func=_report)
    return parser


def main(argv: list[str] | None = None) -> int:
    _configure_stdout()
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        return int(args.func(args))
    except ScenarioError as exc:
        print(f"场景加载失败: {exc}", file=sys.stderr)
        return 2
