from __future__ import annotations

from .interfaces import RobotStateSource
from .models import PlannerConfig, Vector3
from .waypoint_sequence import WaypointSequence


class TaskPlanner:
    def __init__(self, config: PlannerConfig, state_source: RobotStateSource) -> None:
        config.validate()
        self._config = config
        self._state_source = state_source
        self._trajectory = WaypointSequence(
            config.waypoints, config.switch_tol, config.success_tol, loop=config.loop
        )
        self._prev_vel = Vector3(0.0, 0.0, 0.0)

    def reset(self) -> None:
        self._trajectory.reset()
        self._prev_vel = Vector3(0.0, 0.0, 0.0)

    def step(self, dt: float) -> Vector3 | None:
        tcp = self._state_source.current_tcp()
        if tcp is None:
            return None
        if self._state_source.is_emergency_stop() or self._trajectory.is_finished(tcp):
            self._prev_vel = Vector3(0.0, 0.0, 0.0)
            return Vector3(0.0, 0.0, 0.0)

        target = self._trajectory.current_target(tcp)
        err = target - tcp
        dist = err.norm()
        speed = min(self._config.v_nom, self._config.k_approach * dist)
        goal = err * (speed / dist) if dist > 1e-9 else Vector3(0.0, 0.0, 0.0)

        # Ограничиваем рывок скорости пределом ускорения a_max.
        dv = goal - self._prev_vel
        dv_norm = dv.norm()
        max_dv = self._config.a_max * max(dt, 0.0)
        if dv_norm > max_dv > 0.0:
            dv = dv * (max_dv / dv_norm)

        self._prev_vel = self._prev_vel + dv
        return self._prev_vel
