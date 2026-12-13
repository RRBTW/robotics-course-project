from __future__ import annotations

import math

from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import JointState

from task_planner.domain.models import Vector3

ARM_JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7")
# Цепь звеньев Panda из scene.xml: (x, y, z, sin(rx), cos(rx)).
_CHAIN = (
    (0.0, 0.0, 0.333, 0.0, 1.0),
    (0.0, 0.0, 0.0, -1.0, 0.0),
    (0.0, -0.316, 0.0, 1.0, 0.0),
    (0.0825, 0.0, 0.0, 1.0, 0.0),
    (-0.0825, 0.384, 0.0, -1.0, 0.0),
    (0.0, 0.0, 0.0, 1.0, 0.0),
    (0.088, 0.0, 0.0, 1.0, 0.0),
)


def _mul4(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def tcp_from_joints(msg: JointState) -> Vector3:
    # Извлекаем углы joint1..joint7 по имени (или позиционно, если имена пустые).
    if msg.name:
        by_name = dict(zip(msg.name, msg.position))
        qs = [float(by_name.get(name, 0.0)) for name in ARM_JOINTS]
    else:
        qs = [float(msg.position[i]) if i < len(msg.position) else 0.0 for i in range(7)]

    t = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    for (x, y, z, sr, cr), q in zip(_CHAIN, qs):
        cq, sq = math.cos(q), math.sin(q)
        step = [
            [cq, -sq, 0.0, x],
            [cr * sq, cr * cq, -sr, y],
            [sr * sq, sr * cq, cr, z],
            [0.0, 0.0, 0.0, 1.0],
        ]
        t = _mul4(t, step)

    # Смещение сайта tcp (0, 0, 0.11) в системе координат link7.
    px = t[0][2] * 0.11 + t[0][3]
    py = t[1][2] * 0.11 + t[1][3]
    pz = t[2][2] * 0.11 + t[2][3]
    return Vector3(px, py, pz)


def twist_to_msg(vel: Vector3, stamp=None) -> TwistStamped:
    msg = TwistStamped()
    if stamp is not None:
        msg.header.stamp = stamp
    msg.twist.linear.x = float(vel.x)
    msg.twist.linear.y = float(vel.y)
    msg.twist.linear.z = float(vel.z)
    return msg
