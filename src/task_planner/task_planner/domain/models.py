from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Vector3:
    x: float
    y: float
    z: float

    def __add__(self, other: Vector3) -> Vector3:
        return Vector3(self.x + other.x, self.y + other.y, self.z + other.z)

    def __sub__(self, other: Vector3) -> Vector3:
        return Vector3(self.x - other.x, self.y - other.y, self.z - other.z)

    def __mul__(self, scalar: float) -> Vector3:
        return Vector3(self.x * scalar, self.y * scalar, self.z * scalar)

    def norm(self) -> float:
        return math.sqrt(self.x * self.x + self.y * self.y + self.z * self.z)


@dataclass(frozen=True)
class PlannerConfig:
    waypoints: tuple[Vector3, ...] = (
        Vector3(0.48, -0.22, 0.22),
        Vector3(0.44, -0.24, 0.50),
        Vector3(0.38, 0.00, 0.58),
        Vector3(0.44, 0.24, 0.50),
        Vector3(0.48, 0.22, 0.22),
        Vector3(0.38, 0.14, 0.30),
        Vector3(0.54, 0.00, 0.36),
        Vector3(0.38, -0.14, 0.30),
    )
    v_nom: float = 0.22
    a_max: float = 2.0
    rate_hz: float = 20.0
    k_approach: float = 4.0
    switch_tol: float = 0.02
    success_tol: float = 0.02
    loop: bool = False

    def validate(self) -> None:
        if not self.waypoints:
            raise ValueError("Список точек waypoints не может быть пустым")
        if self.v_nom <= 0.0 or self.a_max <= 0.0 or self.rate_hz <= 0.0:
            raise ValueError("v_nom, a_max и rate_hz должны быть больше нуля")
        if self.switch_tol <= 0.0 or self.success_tol <= 0.0:
            raise ValueError("Допуски switch_tol и success_tol должны быть больше нуля")
