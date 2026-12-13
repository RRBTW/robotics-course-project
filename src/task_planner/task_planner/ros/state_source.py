from __future__ import annotations

from cbf_safety_interfaces.msg import SafetyStatus
from sensor_msgs.msg import JointState

from task_planner.domain.interfaces import RobotStateSource
from task_planner.domain.models import Vector3
from task_planner.ros import conversions


class RosStateSource(RobotStateSource):
    def __init__(self) -> None:
        self._latest_tcp: Vector3 | None = None
        self._emergency_stop = False

    def on_joint_state(self, msg: JointState) -> None:
        self._latest_tcp = conversions.tcp_from_joints(msg)

    def on_safety_status(self, msg: SafetyStatus) -> None:
        self._emergency_stop = bool(msg.emergency_stop)

    def current_tcp(self) -> Vector3 | None:
        return self._latest_tcp

    def is_emergency_stop(self) -> bool:
        return self._emergency_stop
