"""Tests for local trajectory time parameterization."""

import math

import pytest

from local_trajectory_planner.reference_path import (
    build_local_reference,
)

from local_trajectory_planner.lateral_lattice import (
    build_lateral_lattice,
    search_lateral_lattice,
)

from local_trajectory_planner.lattice_graph import LocalPath

from local_trajectory_planner.trajectory_builder import (
    build_trajectory,
)

from local_trajectory_planner.velocity_profile import (
    VelocityLimits,
)


def straight_path(length=50.0, ego_d=0.0):
    reference = build_local_reference(
        [(0.0, 0.0), (length, 0.0)],
        0.0, ego_d, 0.0,
    )

    return search_lateral_lattice(
        build_lateral_lattice(reference)
    )


def test_valid_trajectory():
    result = build_trajectory(
        straight_path(),
        initial_velocity_mps=0.0,
    )

    assert result.valid
    assert result.reason == "OK"
    assert len(result.points) == 41


def test_initial_time():
    result = build_trajectory(straight_path(), 0.0)

    assert result.valid
    assert result.points[0].time_from_start_s == 0.0


def test_strictly_increasing_time():
    result = build_trajectory(straight_path(), 0.0)

    assert result.valid

    for a, b in zip(result.points, result.points[1:]):
        assert b.time_from_start_s > a.time_from_start_s


def test_rolling_horizon_duration():
    result = build_trajectory(straight_path(), 0.0)

    assert result.valid
    assert result.duration_s == pytest.approx(
        5.6666667,
        abs=0.05,
    )


def test_terminal_stop_duration():
    result = build_trajectory(
        straight_path(),
        0.0,
        stop_at_end=True,
    )

    assert result.valid
    assert result.duration_s == pytest.approx(
        6.9166667,
        abs=0.05,
    )


def test_terminal_stop_velocity():
    result = build_trajectory(
        straight_path(),
        0.0,
        stop_at_end=True,
    )

    assert result.valid
    assert result.points[-1].longitudinal_velocity_mps == 0.0


def test_initial_velocity_preserved():
    result = build_trajectory(
        straight_path(),
        2.0,
    )

    assert result.valid
    assert result.points[0].longitudinal_velocity_mps == 2.0


def test_distance_consistency():
    result = build_trajectory(straight_path(), 0.0)

    assert result.valid
    assert result.length_m == pytest.approx(20.0)

    for a, b in zip(result.points, result.points[1:]):
        ds = b.distance_m - a.distance_m

        dt = (
            b.time_from_start_s
            - a.time_from_start_s
        )

        expected = 0.5 * (
            a.longitudinal_velocity_mps
            + b.longitudinal_velocity_mps
        ) * dt

        assert ds == pytest.approx(expected)


def test_acceleration_consistency():
    result = build_trajectory(
        straight_path(),
        0.0,
        stop_at_end=True,
    )

    assert result.valid

    for a, b in zip(result.points, result.points[1:]):
        dt = (
            b.time_from_start_s
            - a.time_from_start_s
        )

        dv = (
            b.longitudinal_velocity_mps
            - a.longitudinal_velocity_mps
        )

        assert (
            a.longitudinal_acceleration_mps2
            == pytest.approx(dv / dt)
        )


def test_acceleration_limits():
    limits = VelocityLimits()

    result = build_trajectory(
        straight_path(),
        0.0,
        stop_at_end=True,
        velocity_limits=limits,
    )

    assert result.valid

    for point in result.points:
        a = point.longitudinal_acceleration_mps2

        assert a <= limits.max_acceleration_mps2 + 1e-8
        assert a >= -limits.max_deceleration_mps2 - 1e-8


def test_final_acceleration_convention():
    result = build_trajectory(straight_path(), 0.0)

    assert result.valid
    assert result.points[-1].longitudinal_acceleration_mps2 == 0.0


def test_geometry_preserved():
    path = straight_path(ego_d=0.4)
    result = build_trajectory(path, 0.0)

    assert result.valid

    for sample, point in zip(path.samples, result.points):
        assert point.x == sample.x
        assert point.y == sample.y
        assert point.heading_rad == sample.heading_rad


def test_cartesian_path_length():
    result = build_trajectory(
        straight_path(ego_d=0.4),
        0.0,
    )

    assert result.valid
    assert result.length_m > 20.0


def test_invalid_path():
    result = build_trajectory(
        LocalPath(False, "NO_GRAPH_PATH"),
        0.0,
    )

    assert not result.valid
    assert result.reason == "INVALID_PATH"
    assert result.points == ()


def test_infeasible_braking():
    result = build_trajectory(
        straight_path(length=3.0),
        5.0,
        stop_at_end=True,
    )

    assert not result.valid
    assert result.reason == "INSUFFICIENT_BRAKING_DISTANCE"


def test_nonfinite_initial_velocity():
    result = build_trajectory(
        straight_path(),
        math.nan,
    )

    assert not result.valid
    assert result.reason == "INVALID_INITIAL_VELOCITY"


def test_steering_curvature_consistency():
    result = build_trajectory(
        straight_path(ego_d=0.4),
        0.0,
    )

    assert result.valid

    for point in result.points:
        expected = math.atan(2.8 * point.curvature)

        assert point.steering_angle_rad == pytest.approx(
            expected
        )
