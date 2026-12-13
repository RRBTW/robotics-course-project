from __future__ import annotations

from abc import ABC, abstractmethod

from .models import Vector3


class RobotStateSource(ABC):
    @abstractmethod
    def current_tcp(self) -> Vector3 | None:
        """Возвращает текущее положение кисти или None, если данных ещё нет."""

    @abstractmethod
    def is_emergency_stop(self) -> bool:
        """Возвращает True при активной аварийной остановке защитного фильтра."""
