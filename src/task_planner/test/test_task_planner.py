import pytest

from task_planner.domain.interfaces import RobotStateSource
from task_planner.domain.models import PlannerConfig, Vector3
from task_planner.domain.planner import TaskPlanner
from task_planner.domain.waypoint_sequence import WaypointSequence


class FakeStateSource(RobotStateSource):
    def __init__(self, tcp: Vector3 | None, emergency_stop: bool = False) -> None:
        self.tcp = tcp
        self.emergency_stop = emergency_stop

    def current_tcp(self) -> Vector3 | None:
        return self.tcp

    def is_emergency_stop(self) -> bool:
        return self.emergency_stop


def test_planner_reaches_final_waypoint() -> None:
    cfg = PlannerConfig(
        waypoints=(Vector3(0.4, -0.1, 0.3), Vector3(0.4, 0.1, 0.3), Vector3(0.4, 0.1, 0.2)),
        v_nom=0.4,
        a_max=4.0,
        k_approach=5.0,
        switch_tol=0.01,
        success_tol=0.02,
    )
    source = FakeStateSource(Vector3(0.35, -0.1, 0.3))
    planner = TaskPlanner(cfg, source)
    dt = 0.05
    for _ in range(200):
        vel = planner.step(dt)
        assert vel is not None
        assert vel.norm() <= cfg.v_nom + 1e-6
        source.tcp = source.tcp + vel * dt
        if (cfg.waypoints[-1] - source.tcp).norm() < cfg.success_tol:
            break
    assert (cfg.waypoints[-1] - source.tcp).norm() < cfg.success_tol


def test_planner_stops_on_emergency() -> None:
    cfg = PlannerConfig(waypoints=(Vector3(1.0, 0.0, 0.0),))
    source = FakeStateSource(Vector3(0.0, 0.0, 0.0), emergency_stop=True)
    planner = TaskPlanner(cfg, source)
    vel = planner.step(0.05)
    assert vel == Vector3(0.0, 0.0, 0.0)


def test_planner_returns_none_without_tcp() -> None:
    cfg = PlannerConfig(waypoints=(Vector3(1.0, 0.0, 0.0),))
    planner = TaskPlanner(cfg, FakeStateSource(None))
    assert planner.step(0.05) is None


def test_config_validation_rejects_invalid_params() -> None:
    with pytest.raises(ValueError):
        PlannerConfig(waypoints=()).validate()
    with pytest.raises(ValueError):
        PlannerConfig(v_nom=0.0).validate()


def test_waypoint_sequence_advances() -> None:
    seq = WaypointSequence((Vector3(0.0, 0.0, 0.0), Vector3(1.0, 0.0, 0.0)), switch_tol=0.05, success_tol=0.05)
    assert seq.current_target(Vector3(0.01, 0.0, 0.0)) == Vector3(1.0, 0.0, 0.0)
    assert seq.is_finished(Vector3(1.01, 0.0, 0.0))


def test_waypoint_sequence_loops() -> None:
    seq = WaypointSequence(
        (Vector3(0.0, 0.0, 0.0), Vector3(1.0, 0.0, 0.0)),
        switch_tol=0.05,
        success_tol=0.05,
        loop=True,
    )
    assert seq.current_target(Vector3(0.01, 0.0, 0.0)) == Vector3(1.0, 0.0, 0.0)
    assert seq.current_target(Vector3(1.01, 0.0, 0.0)) == Vector3(0.0, 0.0, 0.0)
    assert not seq.is_finished(Vector3(1.01, 0.0, 0.0))
