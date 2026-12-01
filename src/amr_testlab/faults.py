"""Fault injection windows and time-triggered scenario actions."""

from __future__ import annotations

from dataclasses import dataclass, field

from .model import ActionSpec, FaultSpec


@dataclass(frozen=True, slots=True)
class FaultEffects:
    lidar_available: bool = True
    command_latency_s: float = 0.0
    traction_left: float = 1.0
    traction_right: float = 1.0


class FaultManager:
    def __init__(self, faults: tuple[FaultSpec, ...], event_sink: list[dict]) -> None:
        self.faults = list(faults)
        self._event_sink = event_sink
        self._active: set[int] = set()

    def update(self, time_s: float) -> FaultEffects:
        effects = FaultEffects()
        now_active: set[int] = set()
        for index, fault in enumerate(self.faults):
            if fault.start_s <= time_s < fault.end_s:
                now_active.add(index)
                if index not in self._active:
                    self._event_sink.append(
                        {
                            "t": round(time_s, 3),
                            "type": "fault_start",
                            "message": f"注入故障 {fault.label()}",
                        }
                    )
                if fault.kind == "lidar_dropout":
                    effects = FaultEffects(
                        lidar_available=False,
                        command_latency_s=effects.command_latency_s,
                        traction_left=effects.traction_left,
                        traction_right=effects.traction_right,
                    )
                elif fault.kind == "command_latency":
                    latency = float(fault.params.get("latency_ms", 0.0)) / 1000.0
                    effects = FaultEffects(
                        lidar_available=effects.lidar_available,
                        command_latency_s=max(effects.command_latency_s, latency),
                        traction_left=effects.traction_left,
                        traction_right=effects.traction_right,
                    )
                elif fault.kind == "wheel_slip":
                    factor = float(fault.params.get("factor", 0.5))
                    wheel = str(fault.params.get("wheel", "left"))
                    left = factor if wheel in {"left", "both"} else effects.traction_left
                    right = factor if wheel in {"right", "both"} else effects.traction_right
                    effects = FaultEffects(
                        lidar_available=effects.lidar_available,
                        command_latency_s=effects.command_latency_s,
                        traction_left=left,
                        traction_right=right,
                    )
            elif index in self._active:
                self._event_sink.append(
                    {
                        "t": round(time_s, 3),
                        "type": "fault_end",
                        "message": f"故障结束 {fault.label()}",
                    }
                )
        self._active = now_active
        return effects


class ActionScheduler:
    def __init__(self, actions: tuple[ActionSpec, ...]) -> None:
        self.actions = sorted(actions, key=lambda item: item.at_s)
        self._next_index = 0

    def due(self, time_s: float) -> list[ActionSpec]:
        due: list[ActionSpec] = []
        while self._next_index < len(self.actions):
            action = self.actions[self._next_index]
            if action.at_s > time_s:
                break
            due.append(action)
            self._next_index += 1
        return due

    @property
    def fired_all(self) -> bool:
        return self._next_index >= len(self.actions)
