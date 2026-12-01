"""Independent safety monitor.

The monitor is intentionally separate from the navigation controller: it is
the software equivalent of a safety PLC and must keep working when navigation
commands are delayed, stale or wrong.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from .geometry import Pose, angle_diff


@dataclass(frozen=True, slots=True)
class SafetyDecision:
    stop: bool
    reasons: tuple[str, ...]
    emergency: bool = False


@dataclass(slots=True)
class SafetyMonitor:
    scan_timeout_s: float = 0.35
    jump_threshold_m: float = 0.35
    slip_angular_threshold: float = 0.45
    slip_persist_s: float = 0.35

    _last_odom: Pose | None = None
    _slip_timer: float = 0.0
    _slip_latched: bool = False
    _jump_latched: bool = False
    _last_reasons: tuple[str, ...] = field(default_factory=tuple)
    events: list[dict] = field(default_factory=list)
    intervention_count: int = 0
    sensor_timeout_count: int = 0
    slip_detected: bool = False
    localization_jump_detected: bool = False

    def update(
        self,
        time_s: float,
        odom: Pose,
        gyro_z: float,
        scan_time_s: float,
        estop_requested: bool,
        speed: float,
        dt: float,
    ) -> SafetyDecision:
        reasons: list[str] = []

        if estop_requested:
            reasons.append("EMERGENCY_STOP")

        if scan_time_s < 0.0 or (time_s - scan_time_s) > self.scan_timeout_s:
            reasons.append("LIDAR_TIMEOUT")
            if "LIDAR_TIMEOUT" not in self._last_reasons:
                self.sensor_timeout_count += 1
                self._log(time_s, "雷达数据超时，执行受控停车")

        if self._last_odom is not None and dt > 1e-6:
            step = odom.position.distance_to(self._last_odom.position)
            maximum_step = max(self.jump_threshold_m, abs(speed) * dt * 3.0 + 0.08)
            if step > maximum_step:
                self._jump_latched = True
                self.localization_jump_detected = True
                self._log(time_s, f"定位跳变 {step:.2f} m，安全停车并锁存")

            odom_yaw_rate = angle_diff(odom.theta, self._last_odom.theta) / dt
            slip_error = abs(odom_yaw_rate - gyro_z)
            if slip_error > self.slip_angular_threshold:
                self._slip_timer += dt
            else:
                self._slip_timer = max(0.0, self._slip_timer - dt * 0.5)

            if self._slip_timer >= self.slip_persist_s and not self._slip_latched:
                self._slip_latched = True
                self.slip_detected = True
                self._log(
                    time_s,
                    f"轮速里程计与 IMU 角速度偏差 {slip_error:.2f} rad/s，判定打滑并锁存",
                )
        self._last_odom = odom

        if self._jump_latched:
            reasons.append("LOCALIZATION_JUMP")
        if self._slip_latched:
            reasons.append("WHEEL_SLIP")

        decision = SafetyDecision(
            stop=bool(reasons),
            reasons=tuple(dict.fromkeys(reasons)),
            emergency=estop_requested,
        )
        if decision.stop and not self._last_reasons:
            self.intervention_count += 1
        if decision.reasons != self._last_reasons and decision.stop:
            self._log(time_s, "安全监控介入: " + ", ".join(decision.reasons))
        self._last_reasons = decision.reasons
        return decision

    def _log(self, time_s: float, message: str) -> None:
        self.events.append(
            {"t": round(time_s, 3), "type": "safety", "message": message}
        )
