"""Load and validate declarative YAML scenarios."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml

from .geometry import Pose, Vec2
from .model import (
    ActionSpec,
    CircleObstacle,
    FaultSpec,
    MapSpec,
    MovingObstacleSpec,
    RectObstacle,
    RobotSpec,
    Scenario,
)
from .oracle import THRESHOLD_MAP


class ScenarioError(ValueError):
    """Raised when a scenario file is structurally invalid."""


TOP_LEVEL_KEYS = {
    "name",
    "description",
    "tags",
    "seed",
    "duration_s",
    "map",
    "robot",
    "mission",
    "faults",
    "actions",
    "thresholds",
}
FAULT_KINDS = {"lidar_dropout", "command_latency", "wheel_slip"}
ACTION_KINDS = {"emergency_stop", "release_estop", "odom_jump"}


def _mapping(value: Any, where: str) -> dict[str, Any]:
    if not isinstance(value, dict):
        raise ScenarioError(f"{where} 必须是映射（key: value）")
    return value


def _number(value: Any, where: str, *, minimum: float | None = None) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ScenarioError(f"{where} 必须是数字")
    number = float(value)
    if minimum is not None and number < minimum:
        raise ScenarioError(f"{where} 必须 >= {minimum}")
    return number


def _int(value: Any, where: str, *, minimum: int | None = None) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ScenarioError(f"{where} 必须是整数")
    if minimum is not None and value < minimum:
        raise ScenarioError(f"{where} 必须 >= {minimum}")
    return value


def _vec2(value: Any, where: str) -> Vec2:
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise ScenarioError(f"{where} 必须是 [x, y]")
    return Vec2(_number(value[0], f"{where}[0]"), _number(value[1], f"{where}[1]"))


def _pose(value: Any, where: str) -> Pose:
    if not isinstance(value, (list, tuple)) or len(value) not in {2, 3}:
        raise ScenarioError(f"{where} 必须是 [x, y] 或 [x, y, theta]")
    theta = _number(value[2], f"{where}[2]") if len(value) == 3 else 0.0
    return Pose(_number(value[0], f"{where}[0]"), _number(value[1], f"{where}[1]"), theta)


def _parse_map(data: Any) -> MapSpec:
    mapping = _mapping(data, "map")
    unknown = set(mapping) - {"width", "height", "obstacles", "moving_obstacles"}
    if unknown:
        raise ScenarioError(f"map 包含未知字段: {sorted(unknown)}")
    width = _number(mapping.get("width"), "map.width", minimum=1.0)
    height = _number(mapping.get("height"), "map.height", minimum=1.0)
    obstacles: list[RectObstacle | CircleObstacle] = []
    raw_obstacles = mapping.get("obstacles", [])
    if not isinstance(raw_obstacles, list):
        raise ScenarioError("map.obstacles 必须是列表")
    for index, raw in enumerate(raw_obstacles):
        where = f"map.obstacles[{index}]"
        item = _mapping(raw, where)
        kind = item.get("type")
        label = str(item.get("label", f"obstacle-{index}"))
        if kind == "rect":
            obstacles.append(
                RectObstacle(
                    x=_number(item.get("x"), f"{where}.x"),
                    y=_number(item.get("y"), f"{where}.y"),
                    width=_number(item.get("width"), f"{where}.width", minimum=0.01),
                    height=_number(item.get("height"), f"{where}.height", minimum=0.01),
                    label=label,
                )
            )
        elif kind == "circle":
            obstacles.append(
                CircleObstacle(
                    x=_number(item.get("x"), f"{where}.x"),
                    y=_number(item.get("y"), f"{where}.y"),
                    radius=_number(item.get("radius"), f"{where}.radius", minimum=0.01),
                    label=label,
                )
            )
        else:
            raise ScenarioError(f"{where}.type 必须是 rect 或 circle")

    moving: list[MovingObstacleSpec] = []
    raw_moving = mapping.get("moving_obstacles", [])
    if not isinstance(raw_moving, list):
        raise ScenarioError("map.moving_obstacles 必须是列表")
    for index, raw in enumerate(raw_moving):
        where = f"map.moving_obstacles[{index}]"
        item = _mapping(raw, where)
        path_data = item.get("path")
        if not isinstance(path_data, list) or len(path_data) < 2:
            raise ScenarioError(f"{where}.path 至少需要两个点")
        loop = str(item.get("loop", "pingpong"))
        if loop not in {"once", "pingpong", "loop"}:
            raise ScenarioError(f"{where}.loop 必须是 once、pingpong 或 loop")
        moving.append(
            MovingObstacleSpec(
                label=str(item.get("label", f"moving-{index}")),
                radius=_number(item.get("radius"), f"{where}.radius", minimum=0.01),
                path=tuple(
                    _vec2(point, f"{where}.path[{point_index}]")
                    for point_index, point in enumerate(path_data)
                ),
                speed=_number(item.get("speed"), f"{where}.speed", minimum=0.0),
                start_s=_number(item.get("start_s", 0.0), f"{where}.start_s", minimum=0.0),
                loop=loop,
            )
        )
    return MapSpec(
        width=width,
        height=height,
        obstacles=tuple(obstacles),
        moving_obstacles=tuple(moving),
    )


def _parse_faults(data: Any) -> tuple[FaultSpec, ...]:
    if data is None:
        return ()
    if not isinstance(data, list):
        raise ScenarioError("faults 必须是列表")
    faults: list[FaultSpec] = []
    for index, raw in enumerate(data):
        where = f"faults[{index}]"
        item = _mapping(raw, where)
        kind = str(item.get("type", ""))
        if kind not in FAULT_KINDS:
            raise ScenarioError(f"{where}.type 必须是 {sorted(FAULT_KINDS)} 之一")
        start_s = _number(item.get("start_s", 0.0), f"{where}.start_s", minimum=0.0)
        duration_s = _number(item.get("duration_s", 1.0), f"{where}.duration_s", minimum=0.01)
        params = {
            key: value
            for key, value in item.items()
            if key not in {"type", "start_s", "duration_s"}
        }
        if kind == "command_latency":
            latency = _number(params.get("latency_ms"), f"{where}.latency_ms", minimum=0.0)
            if latency > 1000:
                raise ScenarioError(f"{where}.latency_ms 不能超过 1000")
        if kind == "wheel_slip":
            factor = _number(params.get("factor"), f"{where}.factor", minimum=0.01)
            if factor > 1.0:
                raise ScenarioError(f"{where}.factor 必须在 (0, 1] 之间")
            wheel = str(params.get("wheel", "left"))
            if wheel not in {"left", "right", "both"}:
                raise ScenarioError(f"{where}.wheel 必须是 left、right 或 both")
        faults.append(
            FaultSpec(
                kind=kind,
                start_s=start_s,
                duration_s=duration_s,
                params=params,
            )
        )
    return tuple(faults)


def _parse_actions(data: Any) -> tuple[ActionSpec, ...]:
    if data is None:
        return ()
    if not isinstance(data, list):
        raise ScenarioError("actions 必须是列表")
    actions: list[ActionSpec] = []
    for index, raw in enumerate(data):
        where = f"actions[{index}]"
        item = _mapping(raw, where)
        kind = str(item.get("type", ""))
        if kind not in ACTION_KINDS:
            raise ScenarioError(f"{where}.type 必须是 {sorted(ACTION_KINDS)} 之一")
        at_s = _number(item.get("at_s"), f"{where}.at_s", minimum=0.0)
        params = {
            key: value
            for key, value in item.items()
            if key not in {"type", "at_s"}
        }
        if kind == "odom_jump":
            _number(params.get("dx", 0.0), f"{where}.dx")
            _number(params.get("dy", 0.0), f"{where}.dy")
        actions.append(ActionSpec(at_s=at_s, kind=kind, params=params))
    return tuple(actions)


def _parse_robot_spec(data: Any) -> RobotSpec:
    if data is None:
        return RobotSpec()
    mapping = _mapping(data, "robot.spec")
    allowed = set(RobotSpec.__dataclass_fields__)
    unknown = set(mapping) - allowed
    if unknown:
        raise ScenarioError(f"robot.spec 包含未知字段: {sorted(unknown)}")
    return RobotSpec(**mapping)


def load_scenario(path: Path) -> Scenario:
    path = Path(path)
    try:
        raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    except OSError as exc:
        raise ScenarioError(f"无法读取场景文件 {path}: {exc}") from exc
    except yaml.YAMLError as exc:
        raise ScenarioError(f"YAML 解析失败 {path}: {exc}") from exc

    data = _mapping(raw, path.name)
    unknown = set(data) - TOP_LEVEL_KEYS
    if unknown:
        raise ScenarioError(f"场景包含未知字段: {sorted(unknown)}")

    name = str(data.get("name", "")).strip()
    if not name:
        raise ScenarioError("name 不能为空")
    tags = data.get("tags", [])
    if not isinstance(tags, list) or not all(isinstance(tag, str) for tag in tags):
        raise ScenarioError("tags 必须是字符串列表")

    map_spec = _parse_map(data.get("map"))
    robot_data = _mapping(data.get("robot", {}), "robot")
    start = _pose(robot_data.get("start"), "robot.start")
    if not (0.0 <= start.x <= map_spec.width and 0.0 <= start.y <= map_spec.height):
        raise ScenarioError("robot.start 必须位于地图边界内")
    goal_tolerance = _number(
        robot_data.get("goal_tolerance", 0.22), "robot.goal_tolerance", minimum=0.01
    )
    robot_spec = _parse_robot_spec(robot_data.get("spec"))

    mission = _mapping(data.get("mission"), "mission")
    waypoints_data = mission.get("waypoints")
    if not isinstance(waypoints_data, list) or not waypoints_data:
        raise ScenarioError("mission.waypoints 至少需要一个点")
    waypoints = tuple(
        _vec2(point, f"mission.waypoints[{index}]")
        for index, point in enumerate(waypoints_data)
    )
    for index, point in enumerate(waypoints):
        if not (0.0 <= point.x <= map_spec.width and 0.0 <= point.y <= map_spec.height):
            raise ScenarioError(f"mission.waypoints[{index}] 超出地图边界")

    raw_thresholds = _mapping(data.get("thresholds", {}), "thresholds")
    thresholds: dict[str, bool | int | float] = {}
    for key, value in raw_thresholds.items():
        if key not in THRESHOLD_MAP:
            raise ScenarioError(
                f"未知阈值 '{key}'，可用阈值: {sorted(THRESHOLD_MAP)}"
            )
        if not isinstance(value, (bool, int, float)):
            raise ScenarioError(f"thresholds.{key} 必须是布尔值或数字")
        thresholds[key] = value

    duration_s = _number(data.get("duration_s"), "duration_s", minimum=1.0)
    seed = _int(data.get("seed", 7), "seed")
    return Scenario(
        name=name,
        description=str(data.get("description", "")).strip(),
        tags=tuple(tags),
        seed=seed,
        duration_s=duration_s,
        map=map_spec,
        start=start,
        waypoints=waypoints,
        goal_tolerance=goal_tolerance,
        thresholds=thresholds,
        robot_spec=robot_spec,
        faults=_parse_faults(data.get("faults")),
        actions=_parse_actions(data.get("actions")),
        source=str(path),
    )


def load_scenarios(directory: Path) -> list[Scenario]:
    directory = Path(directory)
    paths = sorted(directory.glob("*.yaml")) + sorted(directory.glob("*.yml"))
    if not paths:
        raise ScenarioError(f"{directory} 下没有找到 YAML 场景")
    scenarios = [load_scenario(path) for path in paths]
    names = [scenario.name for scenario in scenarios]
    if len(names) != len(set(names)):
        raise ScenarioError(f"场景 name 重复: {names}")
    return scenarios


def select_scenarios(
    scenarios: list[Scenario],
    names: list[str] | None = None,
    tags: list[str] | None = None,
) -> list[Scenario]:
    selected = scenarios
    if names:
        wanted = set(names)
        selected = [scenario for scenario in selected if scenario.name in wanted]
        missing = wanted - {scenario.name for scenario in selected}
        if missing:
            raise ScenarioError(f"找不到场景: {sorted(missing)}")
    if tags:
        selected = [
            scenario
            for scenario in selected
            if any(tag in scenario.tags for tag in tags)
        ]
    if not selected:
        raise ScenarioError("筛选后没有可运行的场景")
    return selected
