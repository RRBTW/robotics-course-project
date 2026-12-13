from __future__ import annotations

from cbf_safety_interfaces.msg import SafetyStatus
from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn
from sensor_msgs.msg import JointState

from task_planner.domain.models import PlannerConfig, Vector3
from task_planner.domain.planner import TaskPlanner
from task_planner.ros import conversions
from task_planner.ros.state_source import RosStateSource


class TaskPlannerNode(LifecycleNode):
    def __init__(self) -> None:
        super().__init__("task_planner")
        self.declare_parameter("v_nom", 0.22)
        self.declare_parameter("a_max", 2.0)
        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("k_approach", 4.0)
        self.declare_parameter("switch_tol", 0.02)
        self.declare_parameter("success_tol", 0.02)
        self.declare_parameter("loop", False)

        self._planner: TaskPlanner | None = None
        self._state_source: RosStateSource | None = None
        self._twist_pub = None
        self._joint_sub = None
        self._safety_sub = None
        self._timer = None
        self._dt = 0.05
        self._active = False

    def _load_config(self) -> PlannerConfig:
        cfg = PlannerConfig(
            v_nom=float(self.get_parameter("v_nom").value),
            a_max=float(self.get_parameter("a_max").value),
            rate_hz=float(self.get_parameter("rate_hz").value),
            k_approach=float(self.get_parameter("k_approach").value),
            switch_tol=float(self.get_parameter("switch_tol").value),
            success_tol=float(self.get_parameter("success_tol").value),
            loop=bool(self.get_parameter("loop").value),
        )
        cfg.validate()
        return cfg

    def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn:
        cfg = self._load_config()
        self._dt = 1.0 / cfg.rate_hz
        self._state_source = RosStateSource()
        self._planner = TaskPlanner(cfg, self._state_source)

        self._twist_pub = self.create_lifecycle_publisher(TwistStamped, "desired_tcp_twist", 10)
        self._joint_sub = self.create_subscription(JointState, "joint_states", self._state_source.on_joint_state, 10)
        self._safety_sub = self.create_subscription(SafetyStatus, "safety_status", self._state_source.on_safety_status, 10)
        self._timer = self.create_timer(self._dt, self._on_timer)
        self.get_logger().info("Узел task_planner настроен")
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        if self._planner is not None:
            self._planner.reset()
        self._active = True
        return super().on_activate(state)

    def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._active = False
        self._publish_vel(Vector3(0.0, 0.0, 0.0))
        return super().on_deactivate(state)

    def on_cleanup(self, state: LifecycleState) -> TransitionCallbackReturn:
        if self._timer is not None:
            self.destroy_timer(self._timer)
        for handle in (self._joint_sub, self._safety_sub, self._twist_pub):
            if handle is not None:
                self.destroy_entity(handle)
        self._timer = self._joint_sub = self._safety_sub = self._twist_pub = None
        self._planner = self._state_source = None
        return TransitionCallbackReturn.SUCCESS

    def _on_timer(self) -> None:
        if not self._active or self._planner is None:
            return
        vel = self._planner.step(self._dt)
        if vel is not None:
            self._publish_vel(vel)

    def _publish_vel(self, vel: Vector3) -> None:
        if self._twist_pub is None or not self._twist_pub.is_activated:
            return
        msg = conversions.twist_to_msg(vel, self.get_clock().now().to_msg())
        self._twist_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TaskPlannerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
