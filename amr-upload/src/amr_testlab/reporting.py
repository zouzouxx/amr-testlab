"""Self-contained HTML report builder.

The report has no CDN, JavaScript or font dependency: it renders correctly from
a CI artifact or an air-gapped laptop, which matters for robotics teams.
"""

from __future__ import annotations

import html
import json
import platform
import sys
from datetime import datetime
from pathlib import Path
from typing import Any

from .svg import render_map, render_speed_chart

STATUS_LABELS = {
    "passed": "通过",
    "failed": "失败",
    "error": "异常",
}

CSS = """
:root {
  --ink: #0f172a;
  --muted: #64748b;
  --line: #e2e8f0;
  --paper: #ffffff;
  --bg: #f1f5f9;
  --teal: #0f766e;
  --green: #15803d;
  --red: #b91c1c;
  --amber: #b45309;
  --blue: #1d4ed8;
}
* { box-sizing: border-box; }
html { scroll-behavior: smooth; }
body {
  margin: 0;
  color: var(--ink);
  background: var(--bg);
  font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", "Microsoft YaHei",
    "PingFang SC", "Noto Sans SC", sans-serif;
  line-height: 1.55;
}
a { color: var(--blue); text-decoration: none; }
a:hover { text-decoration: underline; }
.hero {
  color: #e2e8f0;
  background:
    radial-gradient(900px 420px at 88% -10%, rgba(45, 212, 191, 0.30), transparent 65%),
    radial-gradient(700px 380px at 6% 110%, rgba(59, 130, 246, 0.25), transparent 60%),
    linear-gradient(135deg, #0b1220 0%, #111d33 58%, #0b2b33 100%);
  border-bottom: 4px solid #2dd4bf;
}
.hero-inner { max-width: 1180px; margin: 0 auto; padding: 46px 28px 38px; }
.brand {
  display: inline-flex; align-items: center; gap: 9px;
  font: 600 12px/1.2 ui-monospace, SFMono-Regular, Consolas, monospace;
  letter-spacing: .18em; text-transform: uppercase; color: #5eead4;
}
.brand-dot { width: 8px; height: 8px; border-radius: 50%; background: #2dd4bf; box-shadow: 0 0 14px #2dd4bf; }
h1 { margin: 14px 0 8px; font-size: clamp(28px, 4vw, 42px); line-height: 1.12; letter-spacing: -.025em; font-weight: 760; }
.subtitle { margin: 0; max-width: 780px; color: #a9b8cc; font-size: 15px; }
.meta-row { display: flex; flex-wrap: wrap; gap: 8px 20px; margin-top: 22px; color: #8fa2ba; font-size: 12.5px; }
.meta-row code { color: #c7d2fe; background: rgba(255,255,255,.07); padding: 2px 7px; border-radius: 5px; }
main { max-width: 1180px; margin: 0 auto; padding: 28px 24px 56px; }
.summary { display: grid; grid-template-columns: repeat(4, minmax(0, 1fr)); gap: 14px; margin-top: -48px; }
.stat {
  background: var(--paper); border: 1px solid var(--line); border-radius: 14px;
  padding: 18px 20px 16px; box-shadow: 0 12px 30px rgba(15, 23, 42, .07);
  position: relative; overflow: hidden;
}
.stat::before { content: ""; position: absolute; inset: 0 auto 0 0; width: 4px; background: var(--teal); }
.stat.red::before { background: var(--red); }
.stat.blue::before { background: var(--blue); }
.stat.amber::before { background: var(--amber); }
.stat-label { color: var(--muted); font-size: 12px; letter-spacing: .05em; }
.stat-value { margin-top: 3px; font-size: 30px; line-height: 1.15; font-weight: 780; letter-spacing: -.03em; }
.stat-note { color: var(--muted); font-size: 11.5px; margin-top: 3px; }
h2 { font-size: 21px; margin: 34px 0 12px; letter-spacing: -.015em; }
.section-note { color: var(--muted); font-size: 13px; margin: -6px 0 14px; }
.table-wrap { overflow-x: auto; background: var(--paper); border: 1px solid var(--line); border-radius: 14px; box-shadow: 0 6px 20px rgba(15,23,42,.04); }
table { width: 100%; border-collapse: collapse; font-size: 13px; }
th { text-align: left; color: var(--muted); font-weight: 650; font-size: 11px; letter-spacing: .05em; text-transform: uppercase; background: #f8fafc; border-bottom: 1px solid var(--line); padding: 11px 13px; white-space: nowrap; }
td { padding: 11px 13px; border-bottom: 1px solid #eef2f7; vertical-align: middle; }
tr:last-child td { border-bottom: 0; }
tr:hover td { background: #fbfdff; }
.pill { display: inline-flex; align-items: center; gap: 5px; padding: 3px 9px; border-radius: 999px; font-size: 11px; font-weight: 700; white-space: nowrap; }
.pill.passed { color: #166534; background: #dcfce7; }
.pill.failed { color: #991b1b; background: #fee2e2; }
.pill.error { color: #92400e; background: #fef3c7; }
.tag { display: inline-block; padding: 2px 7px; margin: 2px 3px 2px 0; border-radius: 5px; background: #eff6ff; color: #1e40af; font: 600 10.5px/1.5 ui-monospace, Consolas, monospace; }
.tag.fault { background: #fff7ed; color: #9a3412; }
.tag.safety { background: #fef2f2; color: #991b1b; }
.scenario {
  background: var(--paper); border: 1px solid var(--line); border-radius: 16px;
  margin: 18px 0; overflow: hidden; box-shadow: 0 8px 26px rgba(15,23,42,.05);
  scroll-margin-top: 18px;
}
.scenario.failed { border-left: 5px solid var(--red); }
.scenario.error { border-left: 5px solid var(--amber); }
.scenario-head { padding: 20px 22px 14px; border-bottom: 1px solid #edf2f7; }
.scenario-title-row { display: flex; flex-wrap: wrap; align-items: center; gap: 10px; }
.scenario h3 { margin: 0; font-size: 19px; letter-spacing: -.01em; }
.scenario-desc { color: #475569; margin: 7px 0 9px; font-size: 13.5px; max-width: 980px; }
.scenario-meta { display: flex; flex-wrap: wrap; gap: 7px 16px; color: var(--muted); font-size: 11.5px; }
.scenario-body { padding: 18px 22px 20px; }
.visual-grid { display: grid; grid-template-columns: minmax(0, 1.55fr) minmax(300px, .95fr); gap: 18px; }
.panel-title { font-size: 11px; letter-spacing: .08em; color: var(--muted); text-transform: uppercase; font-weight: 700; margin: 0 0 8px; }
.map-svg, .speed-svg { width: 100%; height: auto; display: block; border-radius: 10px; }
.map-svg { background: #eef2f7; border: 1px solid var(--line); }
.speed-svg { margin-top: 6px; background: #fbfdff; border: 1px solid var(--line); }
.axis-label { fill: #64748b; font-size: 10.5px; font-family: ui-monospace, Consolas, monospace; }
.obstacle-label { fill: #475569; font-size: 9.5px; font-weight: 600; }
.moving-label { fill: #c2410c; font-size: 9.5px; font-weight: 700; }
.legend-label { fill: #64748b; font-size: 10px; }
.estop-mark { fill: #fff; font-size: 11px; font-weight: 800; }
.estop-label { fill: #b91c1c; font-size: 9.5px; font-weight: 800; }
.metric-grid { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 8px; }
.metric { background: #f8fafc; border: 1px solid #edf2f7; border-radius: 9px; padding: 8px 10px; }
.metric-label { color: var(--muted); font-size: 10.5px; }
.metric-value { font: 700 14px/1.35 ui-monospace, Consolas, monospace; margin-top: 2px; }
.metric-value.good { color: var(--green); }
.metric-value.bad { color: var(--red); }
.checks { margin-top: 16px; }
.checks table { font-size: 12px; }
.checks th, .checks td { padding: 7px 9px; }
.check-pass { color: var(--green); font-weight: 800; }
.check-fail { color: var(--red); font-weight: 800; }
.check-message { color: #475569; }
.bar { display: flex; gap: 3px; align-items: center; }
.bar span { height: 4px; border-radius: 2px; background: #cbd5e1; flex: 1; }
.bar span.on { background: var(--teal); }
.empty { padding: 22px; color: var(--muted); text-align: center; border: 1px dashed var(--line); border-radius: 10px; }
.timeline { list-style: none; margin: 0; padding: 0; }
.timeline li { display: grid; grid-template-columns: 58px 78px 1fr; gap: 10px; padding: 6px 0; border-bottom: 1px dashed #e8eef5; font-size: 12px; }
.timeline li:last-child { border-bottom: 0; }
.event-time { color: var(--muted); font: 11px/1.6 ui-monospace, Consolas, monospace; }
.event-type { font: 600 10px/1.8 ui-monospace, Consolas, monospace; color: #475569; }
.event-type.fault_start, .event-type.collision { color: var(--red); }
.event-type.estop { color: #b91c1c; }
.event-type.mission, .event-type.run_end { color: var(--teal); }
details { margin-top: 14px; border-top: 1px solid #edf2f7; padding-top: 12px; }
summary { cursor: pointer; color: #334155; font-size: 12.5px; font-weight: 650; }
pre { background: #0f172a; color: #dbeafe; padding: 12px 14px; border-radius: 9px; overflow-x: auto; font-size: 11.5px; line-height: 1.55; }
footer { max-width: 1180px; margin: 0 auto; padding: 0 24px 40px; color: var(--muted); font-size: 12px; }
.repro { background: #0f172a; color: #e2e8f0; border-radius: 10px; padding: 10px 14px; font: 12px/1.6 ui-monospace, Consolas, monospace; overflow-x: auto; }
.repro span { color: #5eead4; }
@media (max-width: 900px) {
  .summary { grid-template-columns: repeat(2, minmax(0, 1fr)); }
  .visual-grid { grid-template-columns: 1fr; }
}
@media (max-width: 560px) {
  .hero-inner { padding: 34px 18px 30px; }
  main { padding: 20px 12px 40px; }
  .summary { gap: 9px; }
  .stat { padding: 14px; }
  .stat-value { font-size: 24px; }
  .scenario-body, .scenario-head { padding-left: 14px; padding-right: 14px; }
  .metric-grid { grid-template-columns: 1fr 1fr; }
}
@media print {
  body { background: #fff; }
  .hero { background: #0f172a !important; -webkit-print-color-adjust: exact; print-color-adjust: exact; }
  .scenario, .stat, .table-wrap { box-shadow: none; break-inside: avoid; }
  details { display: block; }
  details > summary { display: none; }
}
"""


def discover_results(root: Path) -> list[Path]:
    root = Path(root)
    return sorted(root.rglob("result.json"))


def load_results(paths: list[Path]) -> list[dict[str, Any]]:
    results: list[dict[str, Any]] = []
    for path in paths:
        try:
            results.append(json.loads(Path(path).read_text(encoding="utf-8")))
        except (OSError, json.JSONDecodeError) as exc:
            results.append(
                {
                    "scenario": Path(path).parent.name,
                    "description": f"无法读取结果文件: {exc}",
                    "status": "error",
                    "metrics": {},
                    "checks": [],
                    "events": [],
                    "trajectory": [],
                    "speed_profile": [],
                    "scenario_snapshot": {},
                    "tags": [],
                    "seed": 0,
                    "sim_time_s": 0,
                    "error": str(exc),
                }
            )
    return results


def _fmt(value: Any, digits: int = 2) -> str:
    if value is None:
        return "—"
    if isinstance(value, bool):
        return "是" if value else "否"
    if isinstance(value, (int, float)):
        if float(value).is_integer():
            return str(int(value))
        return f"{value:.{digits}f}".rstrip("0").rstrip(".")
    return html.escape(str(value))


def _metric_boxes(result: dict[str, Any]) -> str:
    metrics = result.get("metrics", {})
    selected = [
        ("completed", "任务完成"),
        ("collisions", "碰撞次数"),
        ("min_clearance_m", "最小安全间隙"),
        ("mission_time_s", "任务耗时"),
        ("goal_error_m", "终点误差"),
        ("cross_track_rmse_m", "横向误差 RMSE"),
        ("estop_response_ms", "急停响应"),
        ("stopping_distance_m", "制动距离"),
        ("safety_interventions", "安全介入"),
        ("odom_drift_m", "里程计漂移"),
    ]
    boxes: list[str] = []
    for key, label in selected:
        value = metrics.get(key)
        if value is None and key in {
            "estop_response_ms",
            "stopping_distance_m",
            "mission_time_s",
        }:
            continue
        bad = False
        if key == "collisions":
            bad = bool(value)
        elif key == "min_clearance_m" and value is not None:
            bad = float(value) < 0.05
        suffix = ""
        if key == "estop_response_ms":
            suffix = " ms"
        elif key == "stopping_distance_m":
            suffix = " m"
        elif key == "mission_time_s":
            suffix = " s"
        elif key == "goal_error_m" or key == "cross_track_rmse_m" or key == "odom_drift_m":
            suffix = " m"
        elif key == "min_clearance_m":
            suffix = " m"
        css = "bad" if bad else ""
        boxes.append(
            f'<div class="metric"><div class="metric-label">{label}</div>'
            f'<div class="metric-value {css}">{_fmt(value)}{suffix}</div></div>'
        )
    return "".join(boxes)


def _checks_table(result: dict[str, Any]) -> str:
    checks = result.get("checks", [])
    if not checks:
        return '<div class="empty">没有判定结果</div>'
    rows: list[str] = []
    for check in checks:
        passed = bool(check.get("passed"))
        icon = "✓" if passed else "✗"
        css = "check-pass" if passed else "check-fail"
        rows.append(
            "<tr>"
            f'<td class="{css}">{icon}</td>'
            f'<td><code>{html.escape(str(check.get("name", "")))}</code></td>'
            f'<td>{html.escape(str(check.get("actual", "—")))}</td>'
            f'<td>{html.escape(str(check.get("comparator", "")))} '
            f'{html.escape(str(check.get("expected", "")))}</td>'
            f'<td class="check-message">{html.escape(str(check.get("message", "")))}</td>'
            "</tr>"
        )
    return (
        '<div class="checks"><p class="panel-title">判定断言</p>'
        '<table><thead><tr><th></th><th>断言</th><th>实际</th><th>要求</th><th>说明</th></tr></thead>'
        f'<tbody>{"".join(rows)}</tbody></table></div>'
    )


def _events_block(result: dict[str, Any]) -> str:
    events = result.get("events", [])
    if not events:
        return ""
    items: list[str] = []
    for event in events[:40]:
        items.append(
            "<li>"
            f'<span class="event-time">{_fmt(event.get("t"), 2)}s</span>'
            f'<span class="event-type {html.escape(str(event.get("type", "")))}">'
            f'{html.escape(str(event.get("type", "")))}</span>'
            f'<span>{html.escape(str(event.get("message", "")))}</span>'
            "</li>"
        )
    more = (
        f'<p class="section-note">仅显示前 40 条，共 {len(events)} 条事件。</p>'
        if len(events) > 40
        else ""
    )
    return (
        f'<details><summary>事件时间线 · {len(events)} 条</summary>'
        f'<ul class="timeline">{"".join(items)}</ul>{more}</details>'
    )


def _config_block(result: dict[str, Any]) -> str:
    snapshot = result.get("scenario_snapshot", {})
    config = {
        "seed": result.get("seed"),
        "thresholds": snapshot.get("thresholds", {}),
        "faults": snapshot.get("faults", []),
        "actions": snapshot.get("actions", []),
    }
    return (
        "<details><summary>场景配置与判定阈值</summary>"
        f'<pre>{html.escape(json.dumps(config, ensure_ascii=False, indent=2))}</pre>'
        "</details>"
    )


def _tag_html(tag: str) -> str:
    css = ""
    if tag in {"fault"}:
        css = " fault"
    elif tag in {"safety"}:
        css = " safety"
    return f'<span class="tag{css}">{html.escape(tag)}</span>'


def _scenario_card(result: dict[str, Any]) -> str:
    status = str(result.get("status", "error"))
    status_label = STATUS_LABELS.get(status, status)
    name = str(result.get("scenario", "unknown"))
    slug = "".join(character if character.isalnum() else "-" for character in name)
    tags = "".join(_tag_html(str(tag)) for tag in result.get("tags", []))
    checks = result.get("checks", [])
    passed_checks = sum(1 for check in checks if check.get("passed"))
    metrics = result.get("metrics", {})
    sim_time = _fmt(result.get("sim_time_s"), 1)
    error = result.get("error")
    error_block = (
        f'<details><summary>异常堆栈</summary><pre>{html.escape(str(error))}</pre></details>'
        if error
        else ""
    )
    return f"""
<article class="scenario {html.escape(status)}" id="scenario-{slug}">
  <header class="scenario-head">
    <div class="scenario-title-row">
      <h3>{html.escape(name)}</h3>
      <span class="pill {html.escape(status)}">{status_label}</span>
      <span class="tag">{passed_checks}/{len(checks)} 断言</span>
    </div>
    <p class="scenario-desc">{html.escape(str(result.get("description", "")))}</p>
    <div class="scenario-meta">
      <span>{tags}</span>
      <span>seed <code>{_fmt(result.get("seed"))}</code></span>
      <span>仿真 {sim_time}s</span>
      <span>碰撞 {_fmt(metrics.get("collisions", 0))}</span>
      <span>最小间隙 {_fmt(metrics.get("min_clearance_m"))}m</span>
    </div>
  </header>
  <div class="scenario-body">
    <div class="visual-grid">
      <div>
        <p class="panel-title">轨迹与地图</p>
        {render_map(result)}
      </div>
      <div>
        <p class="panel-title">关键指标</p>
        <div class="metric-grid">{_metric_boxes(result)}</div>
        {_checks_table(result)}
      </div>
    </div>
    <p class="panel-title" style="margin-top:18px">速度曲线（m/s）</p>
    {render_speed_chart(result)}
    {_events_block(result)}
    {_config_block(result)}
    {error_block}
  </div>
</article>
"""


def render_report(results: list[dict[str, Any]]) -> str:
    total = len(results)
    passed = sum(1 for result in results if result.get("status") == "passed")
    failed = sum(1 for result in results if result.get("status") == "failed")
    errors = sum(1 for result in results if result.get("status") == "error")
    checks = [check for result in results for check in result.get("checks", [])]
    checks_passed = sum(1 for check in checks if check.get("passed"))
    sim_time = sum(float(result.get("sim_time_s", 0.0) or 0.0) for result in results)
    faults = sum(int(result.get("metrics", {}).get("faults_injected", 0) or 0) for result in results)
    pass_rate = (passed / total * 100.0) if total else 0.0
    generated = datetime.now().astimezone().strftime("%Y-%m-%d %H:%M %Z")

    table_rows: list[str] = []
    for result in results:
        name = str(result.get("scenario", "unknown"))
        slug = "".join(character if character.isalnum() else "-" for character in name)
        status = str(result.get("status", "error"))
        metrics = result.get("metrics", {})
        scenario_checks = result.get("checks", [])
        passed_checks = sum(1 for check in scenario_checks if check.get("passed"))
        tags = " ".join(_tag_html(str(tag)) for tag in result.get("tags", []))
        table_rows.append(
            "<tr>"
            f'<td><a href="#scenario-{slug}"><strong>{html.escape(name)}</strong></a></td>'
            f'<td><span class="pill {html.escape(status)}">{STATUS_LABELS.get(status, status)}</span></td>'
            f'<td>{tags}</td>'
            f'<td>{_fmt(metrics.get("completed"))}</td>'
            f'<td>{_fmt(metrics.get("collisions"))}</td>'
            f'<td>{_fmt(metrics.get("min_clearance_m"))} m</td>'
            f'<td>{_fmt(metrics.get("mission_time_s"), 1)}'
            f'{" s" if metrics.get("mission_time_s") is not None else ""}</td>'
            f'<td>{passed_checks}/{len(scenario_checks)}</td>'
            "</tr>"
        )

    cards = "\n".join(_scenario_card(result) for result in results)
    run_command = "python -m amr_testlab run --profile all"
    verdict = (
        f"{passed}/{total} 个场景通过，{checks_passed}/{len(checks)} 项断言通过"
        if failed == 0 and errors == 0
        else f"{failed} 个场景失败、{errors} 个异常；请查看失败断言"
    )

    return f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>AMR TestLab · 移动机器人测试报告</title>
<style>{CSS}</style>
</head>
<body>
<header class="hero">
  <div class="hero-inner">
    <div class="brand"><span class="brand-dot"></span> AMR TESTLAB / SIMULATION QA</div>
    <h1>移动机器人场景化自动化测试报告</h1>
    <p class="subtitle">固定种子、可复现的闭环仿真；每个场景包含故障注入、量化指标与显式判定。报告完全离线，可直接作为 CI 产物归档。</p>
    <div class="meta-row">
      <span>生成时间 <code>{html.escape(generated)}</code></span>
      <span>Python <code>{html.escape(platform.python_version())}</code></span>
      <span>平台 <code>{html.escape(platform.system())}</code></span>
      <span>种子 <code>deterministic</code></span>
    </div>
  </div>
</header>
<main>
  <section class="summary" aria-label="测试摘要">
    <div class="stat"><div class="stat-label">场景通过率</div><div class="stat-value">{pass_rate:.0f}%</div><div class="stat-note">{passed}/{total} 通过</div></div>
    <div class="stat red"><div class="stat-label">失败 / 异常</div><div class="stat-value">{failed} / {errors}</div><div class="stat-note">{verdict}</div></div>
    <div class="stat blue"><div class="stat-label">断言通过</div><div class="stat-value">{checks_passed}/{len(checks)}</div><div class="stat-note">硬性安全断言 + 场景阈值</div></div>
    <div class="stat amber"><div class="stat-label">仿真时长 / 故障</div><div class="stat-value">{sim_time:.0f}s</div><div class="stat-note">{faults} 个故障注入窗口</div></div>
  </section>

  <h2>测试矩阵</h2>
  <p class="section-note">按场景汇总核心结果；点击场景名跳转到轨迹、判定与事件时间线。</p>
  <div class="table-wrap">
    <table>
      <thead><tr><th>场景</th><th>状态</th><th>标签</th><th>完成</th><th>碰撞</th><th>最小间隙</th><th>任务耗时</th><th>断言</th></tr></thead>
      <tbody>{"".join(table_rows)}</tbody>
    </table>
  </div>

  <h2>场景明细</h2>
  <p class="section-note">轨迹图中颜色代表速度；红色 E-STOP 标记为急停请求位置。所有结果均可在本地使用相同种子复现。</p>
  {cards}

  <h2>复现方式</h2>
  <div class="repro"><span>$</span> {html.escape(run_command)}<br><span>$</span> pytest -q</div>
  <p class="section-note">运行结束后打开 <code>artifacts/report.html</code>；每个场景的原始结果保存在 <code>artifacts/runs/&lt;scenario&gt;/result.json</code>。</p>
</main>
<footer>AMR TestLab · scenario-driven QA for mobile robots · report generated by {html.escape(sys.executable)}</footer>
</body>
</html>
"""


def build_report(results: list[dict[str, Any]], output_path: Path) -> Path:
    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(render_report(results), encoding="utf-8")
    summary = {
        "generated_at": datetime.now().astimezone().isoformat(),
        "total": len(results),
        "passed": sum(1 for result in results if result.get("status") == "passed"),
        "failed": sum(1 for result in results if result.get("status") == "failed"),
        "errors": sum(1 for result in results if result.get("status") == "error"),
        "checks_total": sum(len(result.get("checks", [])) for result in results),
        "checks_passed": sum(
            1
            for result in results
            for check in result.get("checks", [])
            if check.get("passed")
        ),
        "scenarios": [
            {
                "name": result.get("scenario"),
                "status": result.get("status"),
                "metrics": result.get("metrics", {}),
            }
            for result in results
        ],
    }
    (output_path.parent / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    return output_path
