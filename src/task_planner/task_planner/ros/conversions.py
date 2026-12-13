from __future__ import annotations

import math

from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import JointState

from task_planner.domain.models import Vector3


def tcp_from_joints(msg: JointState) -> Vector3:
    # Упрощённая прямая кинематика 3-звенной руки до подключения URDF/KDL модели.
    q = msg.position
    q0 = q[0] if len(q) > 0 else 0.0
    q1 = q[1] if len(q) > 1 else 0.0
    q2 = q[2] if len(q) > 2 else 0.0
    r = 0.35 + 0.25 * math.cos(q1) + 0.15 * math.cos(q1 + q2)
    z = 0.35 + 0.25 * math.sin(q1) + 0.15 * math.sin(q1 + q2)
    return Vector3(r * math.cos(q0), r * math.sin(q0), z)


def twist_to_msg(vel: Vector3, stamp=None) -> TwistStamped:
    msg = TwistStamped()
    if stamp is not None:
        msg.header.stamp = stamp
    msg.twist.linear.x = float(vel.x)
    msg.twist.linear.y = float(vel.y)
    msg.twist.linear.z = float(vel.z)
    return msg
