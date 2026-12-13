from __future__ import annotations

from .models import Vector3


class WaypointSequence:
    def __init__(self, waypoints: tuple[Vector3, ...], switch_tol: float, success_tol: float) -> None:
        if not waypoints:
            raise ValueError("Маршрут не может быть пустым")
        self._points = waypoints
        self._switch_tol = switch_tol
        self._success_tol = success_tol
        self._index = 0

    def reset(self) -> None:
        self._index = 0

    def current_target(self, tcp: Vector3) -> Vector3:
        # Переходим к следующей точке при входе в радиус switch_tol.
        while (
            self._index < len(self._points) - 1
            and (self._points[self._index] - tcp).norm() < self._switch_tol
        ):
            self._index += 1
        return self._points[self._index]

    def is_finished(self, tcp: Vector3) -> bool:
        return self._index == len(self._points) - 1 and (
            (self._points[-1] - tcp).norm() < self._success_tol
        )
