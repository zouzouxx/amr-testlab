"""Dependency-free SVG renderers for the self-contained HTML report."""

from __future__ import annotations

import html
import math
from typing import Any

MAP_WIDTH = 760
MAP_HEIGHT = 420
CHART_WIDTH = 760
CHART_HEIGHT = 190


def _esc(value: Any) -> str:
    return html.escape(str(value), quote=True)


def _slug(value: str) -> str:
    return "".join(character if character.isalnum() else "-" for character in value)


def _downsample(points: list[list[float]], limit: int = 420) -> list[list[float]]:
    if len(points) <= limit:
        return points
    step = max(1, math.ceil(len(points) / limit))
    sampled = points[::step]
    if sampled[-1] != points[-1]:
        sampled.append(points[-1])
    return sampled


def _nearest_trajectory_point(
    trajectory: list[list[float]], time_s: float
) -> list[float] | None:
    if not trajectory:
        return None
    return min(trajectory, key=lambda row: abs(row[0] - time_s))


def _speed_colour(speed: float, max_speed: float) -> str:
    if abs(speed) < 0.04:
        return "#cbd5e1"
    ratio = max(0.0, min(1.0, abs(speed) / max(0.2, max_speed)))
    # Slate blue (slow) -> deep blue (cruise). No red: speed alone is not a fault.
    return f"hsl({215 - 18 * ratio:.0f} 75% {72 - 36 * ratio:.0f}%)"


def render_map(result: dict[str, Any]) -> str:
    snapshot = result.get("scenario_snapshot", {})
    map_data = snapshot.get("map", {})
    width = float(map_data.get("width", 12.0))
    height = float(map_data.get("height", 8.0))
    trajectory = result.get("trajectory", [])
    route = [
        [float(snapshot.get("start", [0, 0])[0]), float(snapshot.get("start", [0, 0])[1])],
        *[[float(point[0]), float(point[1])] for point in snapshot.get("waypoints", [])],
    ]

    padding = 48
    scale = min(
        (MAP_WIDTH - padding * 2) / max(width, 1.0),
        (MAP_HEIGHT - padding * 2) / max(height, 1.0),
    )
    offset_x = (MAP_WIDTH - width * scale) / 2.0
    offset_y = (MAP_HEIGHT - height * scale) / 2.0

    def px(x: float) -> float:
        return offset_x + x * scale

    def py(y: float) -> float:
        return MAP_HEIGHT - offset_y - y * scale

    parts: list[str] = [
        f'<svg class="map-svg" viewBox="0 0 {MAP_WIDTH} {MAP_HEIGHT}" role="img" '
        f'aria-label="{_esc(result.get("scenario", "scenario"))} 的轨迹图">',
        "<defs>",
        '<linearGradient id="floor" x1="0" y1="0" x2="0" y2="1">',
        '<stop offset="0%" stop-color="#f8fafc"/>',
        '<stop offset="100%" stop-color="#eef2f7"/>',
        "</linearGradient>",
        "</defs>",
        f'<rect x="{px(0):.1f}" y="{py(height):.1f}" width="{width * scale:.1f}" '
        f'height="{height * scale:.1f}" rx="10" fill="url(#floor)" stroke="#94a3b8" stroke-width="1.5"/>',
    ]

    grid_step = 2 if width >= 10 else 1
    value = grid_step
    while value < width:
        x = px(value)
        parts.append(
            f'<line x1="{x:.1f}" y1="{py(height):.1f}" x2="{x:.1f}" y2="{py(0):.1f}" '
            'stroke="#dbe3ec" stroke-width="1"/>'
        )
        parts.append(
            f'<text x="{x:.1f}" y="{py(height) + 16:.1f}" text-anchor="middle" '
            f'class="axis-label">{value:g}m</text>'
        )
        value += grid_step
    value = grid_step
    while value < height:
        y = py(value)
        parts.append(
            f'<line x1="{px(0):.1f}" y1="{y:.1f}" x2="{px(width):.1f}" y2="{y:.1f}" '
            'stroke="#dbe3ec" stroke-width="1"/>'
        )
        parts.append(
            f'<text x="{px(0) - 10:.1f}" y="{y + 4:.1f}" text-anchor="end" '
            f'class="axis-label">{value:g}m</text>'
        )
        value += grid_step

    for obstacle in map_data.get("obstacles", []):
        label = _esc(obstacle.get("label", ""))
        if obstacle.get("type") == "rect":
            x = px(float(obstacle["x"]))
            y = py(float(obstacle["y"]) + float(obstacle["height"]))
            w = float(obstacle["width"]) * scale
            h = float(obstacle["height"]) * scale
            parts.append(
                f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="3" '
                'fill="#cbd5e1" stroke="#64748b" stroke-width="1.4"/>'
            )
            parts.append(
                f'<text x="{x + w / 2:.1f}" y="{y + h / 2 + 4:.1f}" text-anchor="middle" '
                f'class="obstacle-label">{label}</text>'
            )
        else:
            cx = px(float(obstacle["x"]))
            cy = py(float(obstacle["y"]))
            radius = float(obstacle["radius"]) * scale
            parts.append(
                f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{radius:.1f}" '
                'fill="#cbd5e1" stroke="#64748b" stroke-width="1.4"/>'
            )

    for moving in map_data.get("moving_obstacles", []):
        path = moving.get("path", [])
        if len(path) >= 2:
            points = " ".join(f"{px(float(point[0])):.1f},{py(float(point[1])):.1f}" for point in path)
            parts.append(
                f'<polyline points="{points}" fill="none" stroke="#f97316" '
                'stroke-width="1.8" stroke-dasharray="5 5" opacity="0.75"/>'
            )
            start = path[0]
            parts.append(
                f'<circle cx="{px(float(start[0])):.1f}" cy="{py(float(start[1])):.1f}" '
                f'r="{float(moving.get("radius", 0.3)) * scale:.1f}" fill="#fed7aa" '
                'stroke="#f97316" stroke-width="1.5"/>'
            )
            parts.append(
                f'<text x="{px(float(start[0])) + 8:.1f}" y="{py(float(start[1])) - 8:.1f}" '
                f'class="moving-label">{_esc(moving.get("label", "moving"))}</text>'
            )

    if len(route) >= 2:
        points = " ".join(f"{px(point[0]):.1f},{py(point[1]):.1f}" for point in route)
        parts.append(
            f'<polyline points="{points}" fill="none" stroke="#94a3b8" '
            'stroke-width="1.6" stroke-dasharray="3 7" opacity="0.9"/>'
        )

    max_speed = max((abs(row[4]) for row in trajectory), default=1.0)
    sampled = _downsample(trajectory)
    for first, second in zip(sampled, sampled[1:]):
        colour = _speed_colour((abs(first[4]) + abs(second[4])) / 2.0, max_speed)
        parts.append(
            f'<line x1="{px(first[1]):.1f}" y1="{py(first[2]):.1f}" '
            f'x2="{px(second[1]):.1f}" y2="{py(second[2]):.1f}" '
            f'stroke="{colour}" stroke-width="3" stroke-linecap="round"/>'
        )

    if route:
        start = route[0]
        parts.append(
            f'<circle cx="{px(start[0]):.1f}" cy="{py(start[1]):.1f}" r="6" '
            'fill="#10b981" stroke="#ffffff" stroke-width="2"/>'
        )
        goal = route[-1]
        parts.append(
            f'<path d="M {px(goal[0]):.1f} {py(goal[1]) - 7:.1f} '
            f'l 7 14 l -14 0 z" fill="#0f766e" stroke="#ffffff" stroke-width="1.5"/>'
        )

    for event in result.get("events", []):
        if event.get("type") == "estop" and "请求" in str(event.get("message", "")):
            point = _nearest_trajectory_point(trajectory, float(event.get("t", 0.0)))
            if point is not None:
                cx, cy = px(point[1]), py(point[2])
                parts.append(
                    f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="8" fill="#dc2626" '
                    'stroke="#ffffff" stroke-width="2"/>'
                )
                parts.append(
                    f'<text x="{cx:.1f}" y="{cy + 4:.1f}" text-anchor="middle" '
                    'class="estop-mark">!</text>'
                )
                parts.append(
                    f'<text x="{cx + 11:.1f}" y="{cy - 8:.1f}" class="estop-label">E-STOP</text>'
                )
        if event.get("type") == "collision":
            point = _nearest_trajectory_point(trajectory, float(event.get("t", 0.0)))
            if point is not None:
                cx, cy = px(point[1]), py(point[2])
                parts.append(
                    f'<g stroke="#dc2626" stroke-width="3" stroke-linecap="round">'
                    f'<line x1="{cx - 7:.1f}" y1="{cy - 7:.1f}" x2="{cx + 7:.1f}" y2="{cy + 7:.1f}"/>'
                    f'<line x1="{cx + 7:.1f}" y1="{cy - 7:.1f}" x2="{cx - 7:.1f}" y2="{cy + 7:.1f}"/>'
                    "</g>"
                )

    legend_y = MAP_HEIGHT - 15
    parts.append(
        f'<line x1="{px(0):.1f}" y1="{legend_y}" x2="{px(0) + 34:.1f}" y2="{legend_y}" '
        'stroke="#1d4ed8" stroke-width="3"/>'
        f'<text x="{px(0) + 40:.1f}" y="{legend_y + 4:.1f}" class="legend-label">实际轨迹（颜色越深速度越快）</text>'
    )
    parts.append(
        f'<line x1="{px(0) + 250:.1f}" y1="{legend_y}" x2="{px(0) + 282:.1f}" y2="{legend_y}" '
        'stroke="#94a3b8" stroke-width="1.6" stroke-dasharray="3 5"/>'
        f'<text x="{px(0) + 288:.1f}" y="{legend_y + 4:.1f}" class="legend-label">规划航点</text>'
    )
    parts.append("</svg>")
    return "".join(parts)


def render_speed_chart(result: dict[str, Any]) -> str:
    profile = result.get("speed_profile", [])
    if len(profile) < 2:
        return '<div class="empty">没有速度数据</div>'
    max_speed = max(1.0, max(abs(row[1]) for row in profile) * 1.15)
    max_time = max(1.0, max(row[0] for row in profile))
    left, right, top, bottom = 46, 16, 18, 32
    plot_w = CHART_WIDTH - left - right
    plot_h = CHART_HEIGHT - top - bottom

    def px(time_s: float) -> float:
        return left + (time_s / max_time) * plot_w

    def py(speed: float) -> float:
        return top + (1.0 - max(0.0, speed) / max_speed) * plot_h

    points = [(px(float(row[0])), py(float(row[1]))) for row in _downsample(profile, 500)]
    path = "M " + " L ".join(f"{x:.1f} {y:.1f}" for x, y in points)
    area = (
        f"M {points[0][0]:.1f} {top + plot_h:.1f} L "
        + " L ".join(f"{x:.1f} {y:.1f}" for x, y in points)
        + f" L {points[-1][0]:.1f} {top + plot_h:.1f} Z"
    )
    chart_id = _slug(str(result.get("scenario", "scenario"))) + "-speed"
    parts: list[str] = [
        f'<svg class="speed-svg" viewBox="0 0 {CHART_WIDTH} {CHART_HEIGHT}" role="img" '
        f'aria-label="{_esc(result.get("scenario", "scenario"))} 的速度曲线">',
        "<defs>",
        f'<linearGradient id="{chart_id}" x1="0" y1="0" x2="0" y2="1">',
        '<stop offset="0%" stop-color="#bfdbfe" stop-opacity="0.9"/>',
        '<stop offset="100%" stop-color="#bfdbfe" stop-opacity="0.1"/>',
        "</linearGradient>",
        "</defs>",
    ]
    for tick in (0.0, max_speed / 2.0, max_speed):
        y = py(tick)
        parts.append(
            f'<line x1="{left}" y1="{y:.1f}" x2="{CHART_WIDTH - right}" y2="{y:.1f}" '
            'stroke="#e2e8f0" stroke-width="1"/>'
        )
        parts.append(
            f'<text x="{left - 8}" y="{y + 4:.1f}" text-anchor="end" '
            f'class="axis-label">{tick:.1f}</text>'
        )
    parts.append(f'<path d="{area}" fill="url(#{chart_id})"/>')
    parts.append(
        f'<path d="{path}" fill="none" stroke="#1d4ed8" stroke-width="2" '
        'stroke-linejoin="round" stroke-linecap="round"/>'
    )
    for tick in (0.0, max_time / 2.0, max_time):
        x = px(tick)
        parts.append(
            f'<line x1="{x:.1f}" y1="{top + plot_h}" x2="{x:.1f}" y2="{top + plot_h + 4}" '
            'stroke="#94a3b8"/>'
        )
        parts.append(
            f'<text x="{x:.1f}" y="{top + plot_h + 20}" text-anchor="middle" '
            f'class="axis-label">{tick:.0f}s</text>'
        )
    for event in result.get("events", []):
        if event.get("type") == "estop" and "请求" in str(event.get("message", "")):
            x = px(float(event.get("t", 0.0)))
            parts.append(
                f'<line x1="{x:.1f}" y1="{top}" x2="{x:.1f}" y2="{top + plot_h}" '
                'stroke="#dc2626" stroke-width="1.4" stroke-dasharray="4 4"/>'
            )
            parts.append(
                f'<text x="{x + 5:.1f}" y="{top + 12}" class="estop-label">E-STOP</text>'
            )
    parts.append("</svg>")
    return "".join(parts)
