import pytest

from labyrinth_drone.domain.report import FlightReport
from labyrinth_drone.model import build_model

PLAN = {"length": 5.0, "time_ms": 100.0, "expanded": 50, "straight": 3, "diagonal": 2,
        "turns": 1, "reason": ""}
IRIS = """<model><fdm_port_in>9002</fdm_port_in><include merge="true">
<uri>model://lidar_3d</uri><name>base_scan</name></include></model>"""
LIDAR = '<sdf><model><link name="base_scan"><sensor/></link></model></sdf>'


def test_planned_length_counts_flown_part_before_replanning():
    report = FlightReport({"smoothing": "full"})
    report.on_position((0, 0))
    report.on_plan(1, PLAN)
    report.on_position((2, 0))
    report.on_plan(1, {**PLAN, "length": 4.0})
    report.on_plan(1, {**PLAN, "reason": "шляху немає"})
    summary = report.summary(True)
    assert summary["planned_length_m"] == 6.0 and summary["travelled_m"] == 2.0
    assert summary["replans"] == 1 and summary["planning_ms_mean"] == 100.0


def test_true_position_is_used_for_distance_and_drift():
    report = FlightReport({})
    report.on_position((0, 0), (0, 0))
    report.on_position((1, 0), (1, 0.1))
    report.on_range(0.7)
    report.on_checkpoint(0.05, 0.08)
    report.takeoff_at, report.landed_at = 10.0, 70.0
    summary = report.summary(True)
    assert summary["max_localization_error_m"] == pytest.approx(0.1)
    assert summary["duration_s"] == 60.0 and summary["min_distance_m"] == 0.7
    assert summary["checkpoint_true_errors_m"] == [0.08]


def test_empty_flight():
    summary = FlightReport({}).summary(False)
    assert summary["duration_s"] is None and summary["planning_ms_mean"] is None


def test_model_gets_lidar_port_and_camera():
    model = build_model(IRIS, LIDAR, instance=2, camera=True)
    assert "9022" in model and "lidar_3d" not in model and 'name="follow"' in model
    assert 'name="follow"' not in build_model(IRIS, LIDAR)


def test_model_without_lidar_is_rejected():
    with pytest.raises(ValueError):
        build_model("<model/>", LIDAR)
