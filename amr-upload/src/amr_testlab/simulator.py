"""Deterministic closed-loop scenario runner."""

from __future__ import annotations

import random
import time
import traceback
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path

from .controller import Mission, NavigationController
from .faults import ActionScheduler, FaultManager
from .metrics import MetricsCollector
from .model import DriveCommand, RunResult, Scenario
from .oracle import evaluate_checks, summarise
from .robot import DifferentialDriveRobot
from .safety import SafetyMonitor
from .world import World


@dataclass(frozen=True, slots=True)
class SimulationOptions:
    physics_dt: float = 0.02
    control_dt: float = 0.10
    record_dt: float = 0.10
    estop_pipeline_delay_s: float = 0.02
    settle_after_goal_s: float = 1.2


def run_scenario(
    scenario: Scenario,
    artifacts_dir: Path | None = None,
    options: SimulationOptions | None = None,
) -> RunResult:
    """Run one scenario and optionally persist ``result.json``.

    Exceptions are captured into an ``error`` result rather than escaping, so a
    broken scenario cannot prevent the remaining regression suite from running.
    """
    options = options or SimulationOptions()
    started_at = datetime.now(timezone.utc).isoformat()
    wall_start = time.perf_counter()
    started = time.perf_counter()
    events: list[dict] = []
    result: RunResult | None = None

    try:
        result = _simulate(scenario, options, events, started_at, wall_start)
    except Exception:
        result = RunResult(
            scenario=scenario.name,
            description=scenario.description,
            tags=list(scenario.tags),
            seed=scenario.seed,
            status="error",
            started_at=started_at,
            sim_time_s=0.0,
            wall_time_s=time.perf_counter() - started,
            completed=False,
            metrics={},
            checks=[],
            events=events,
            trajectory=[],
            speed_profile=[],
            scenario_snapshot=scenario.snapshot(),
            error=traceback.format_exc(),
        )

    if artifacts_dir is not None:
        result.write(Path(artifacts_dir))
    return result


def _simulate(
    scenario: Scenario,
    options: SimulationOptions,
    events: list[dict],
    started_at: str,
    wall_start: float,
) -> RunResult:
    rng = random.Random(scenario.seed)
    world = World(scenario.map)
    robot = DifferentialDriveRobot(scenario.start, scenario.robot_spec, rng)
    mission = Mission(scenario.waypoints, scenario.goal_tolerance)
    controller = NavigationController(scenario.robot_spec)
    safety = SafetyMonitor()
    faults = FaultManager(scenario.faults, events)
    actions = ActionScheduler(scenario.actions)
    metrics = MetricsCollector(scenario.route, scenario.robot_spec)

    latest_scan = None
    scan_time_s = -1.0
    next_control = 0.0
    next_scan = 0.0
    next_record = 0.0
    command_queue: list[tuple[float, DriveCommand]] = []

    estop_requested = False
    estop_request_time: float | None = None
    estop_request_distance = 0.0
    brake_start_time: float | None = None
    stop_time: float | None = None
    stopping_distance: float | None = None
    brake_pending_at: float | None = None

    completed = False
    completed_at: float | None = None
    collision_reported = False
    end_reason = "duration"
    time_s = 0.0
    final_time = 0.0

    while time_s <= scenario.duration_s + 1e-9:
        final_time = min(time_s, scenario.duration_s)

        for action in actions.due(time_s):
            detail = ", ".join(f"{key}={value}" for key, value in action.params.items())
            events.append(
                {
                    "t": round(time_s, 3),
                    "type": "action",
                    "message": f"执行动作 {action.kind}" + (f" ({detail})" if detail else ""),
                }
            )
            if action.kind == "emergency_stop":
                if not estop_requested:
                    estop_requested = True
                    estop_request_time = time_s
                    estop_request_distance = robot.distance_travelled
                    brake_pending_at = time_s + options.estop_pipeline_delay_s
                    events.append(
                        {
                            "t": round(time_s, 3),
                            "type": "estop",
                            "message": "收到急停请求，安全通道开始响应",
                        }
                    )
            elif action.kind == "release_estop":
                estop_requested = False
                brake_pending_at = None
                events.append(
                    {
                        "t": round(time_s, 3),
                        "type": "estop",
                        "message": "急停释放，恢复导航",
                    }
                )
            elif action.kind == "odom_jump":
                robot.apply_odom_offset(
                    float(action.params.get("dx", 0.0)),
                    float(action.params.get("dy", 0.0)),
                )
                events.append(
                    {
                        "t": round(time_s, 3),
                        "type": "fault",
                        "message": "注入定位跳变"
                        f" dx={float(action.params.get('dx', 0.0)):.2f}"
                        f" dy={float(action.params.get('dy', 0.0)):.2f}",
                    }
                )

        effects = faults.update(time_s)

        if time_s + 1e-9 >= next_scan:
            if effects.lidar_available:
                latest_scan = world.scan(
                    robot.pose.position, scenario.robot_spec, time_s, rng
                )
                scan_time_s = time_s
            else:
                latest_scan = None
            next_scan += options.control_dt

        if estop_requested and brake_pending_at is not None and time_s >= brake_pending_at:
            if brake_start_time is None:
                robot.brake()
                brake_start_time = time_s
                events.append(
                    {
                        "t": round(time_s, 3),
                        "type": "estop",
                        "message": "制动器已切断驱动，开始紧急减速",
                    }
                )

        control_tick = time_s + 1e-9 >= next_control
        safety_stop = False
        decision = None
        if control_tick:
            decision = safety.update(
                time_s=time_s,
                odom=robot.odom,
                gyro_z=robot.gyro_z,
                scan_time_s=scan_time_s,
                estop_requested=estop_requested,
                speed=robot.actual_linear,
                dt=options.control_dt,
            )
            safety_stop = decision.stop

            if decision.stop:
                command_queue.clear()
                if decision.emergency and brake_start_time is not None:
                    robot.brake()
                else:
                    robot.command(DriveCommand.stop())
            else:
                if mission.update(robot.odom, time_s):
                    if not completed:
                        completed = True
                        completed_at = time_s
                        events.append(
                            {
                                "t": round(time_s, 3),
                                "type": "mission",
                                "message": "任务完成",
                            }
                        )
                    command = DriveCommand.stop()
                else:
                    command = controller.compute(
                        robot.odom,
                        latest_scan,
                        mission.target,
                        current_speed=robot.actual_linear,
                    )
                if effects.command_latency_s > 0.0:
                    command_queue.append(
                        (time_s + effects.command_latency_s, command)
                    )
                else:
                    robot.command(command)
            next_control += options.control_dt

        if not safety_stop:
            while command_queue and command_queue[0][0] <= time_s + 1e-9:
                _, queued = command_queue.pop(0)
                robot.command(queued)

        robot.step(
            options.physics_dt,
            traction_left=effects.traction_left,
            traction_right=effects.traction_right,
        )
        clearance = world.clearance(
            robot.pose.position, scenario.robot_spec.radius, time_s
        )
        record = time_s + 1e-9 >= next_record
        metrics.update(
            time_s=time_s,
            pose=robot.pose,
            odom=robot.odom,
            speed=robot.actual_linear,
            record=record,
            world_clearance=clearance,
        )
        if record:
            next_record += options.record_dt

        if metrics.collisions and not collision_reported:
            collision_reported = True
            first = metrics.first_collision
            message = "发生碰撞"
            if first is not None:
                message += f" @ ({first[1]:.2f}, {first[2]:.2f})"
            events.append({"t": round(time_s, 3), "type": "collision", "message": message})

        if (
            estop_requested
            and brake_start_time is not None
            and stop_time is None
            and robot.is_stopped
        ):
            stop_time = time_s
            stopping_distance = max(0.0, robot.distance_travelled - estop_request_distance)
            events.append(
                {
                    "t": round(time_s, 3),
                    "type": "estop",
                    "message": "车辆已停稳",
                }
            )

        if completed and completed_at is not None:
            if time_s >= completed_at + options.settle_after_goal_s:
                end_reason = "mission_complete"
                break

        time_s += options.physics_dt

    if completed and completed_at is not None and time_s > scenario.duration_s:
        final_time = scenario.duration_s
    else:
        final_time = min(time_s, scenario.duration_s)

    for event in safety.events:
        events.append(event)
    events.sort(key=lambda item: (item["t"], item["type"]))

    response_ms = None
    if estop_request_time is not None and brake_start_time is not None:
        response_ms = max(0.0, (brake_start_time - estop_request_time) * 1000.0)
    stop_time_ms = None
    if estop_request_time is not None and stop_time is not None:
        stop_time_ms = max(0.0, (stop_time - estop_request_time) * 1000.0)

    metrics_dict = metrics.finalize(
        completed=completed,
        completed_at=completed_at,
        sim_time_s=final_time,
        mission_progress=mission.progress,
        final_pose=robot.pose,
        final_odom=robot.odom,
        final_goal=scenario.final_goal,
        safety_interventions=safety.intervention_count,
        sensor_timeout_count=safety.sensor_timeout_count,
        slip_detected=safety.slip_detected,
        localization_jump_detected=safety.localization_jump_detected,
        estop_response_ms=response_ms,
        estop_stop_time_ms=stop_time_ms,
        stopping_distance_m=stopping_distance,
        fault_count=len(scenario.faults),
    )
    checks = evaluate_checks(scenario, metrics_dict)
    status = "passed" if all(check.passed for check in checks) else "failed"

    trajectory = [
        [round(sample[0], 3), round(sample[1], 4), round(sample[2], 4), round(sample[3], 4), round(sample[4], 4)]
        for sample in metrics.samples
    ]
    speed_profile = [
        [round(sample[0], 3), round(sample[4], 4)] for sample in metrics.samples
    ]
    events.append(
        {
            "t": round(final_time, 3),
            "type": "run_end",
            "message": f"仿真结束（{end_reason}，{summarise(checks)}）",
        }
    )

    return RunResult(
        scenario=scenario.name,
        description=scenario.description,
        tags=list(scenario.tags),
        seed=scenario.seed,
        status=status,
        started_at=started_at,
        sim_time_s=final_time,
        wall_time_s=time.perf_counter() - wall_start,
        completed=completed,
        metrics=metrics_dict,
        checks=checks,
        events=events,
        trajectory=trajectory,
        speed_profile=speed_profile,
        scenario_snapshot=scenario.snapshot(),
    )
