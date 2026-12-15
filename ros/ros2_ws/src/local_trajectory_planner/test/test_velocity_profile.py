"""Tests for constrained longitudinal velocity planning."""

from dataclasses import replace
import math

import pytest

from local_trajectory_planner.reference_path import (
    build_local_reference,
    ReferenceConfig,
)

from local_trajectory_planner.lateral_lattice import (
    build_lateral_lattice,
    search_lateral_lattice,
)

from local_trajectory_planner.lattice_graph import LocalPath

from local_trajectory_planner.velocity_profile import (
    VelocityLimits,
    build_velocity_profile,
)


def straight_path(length=50.0, ego_d=0.0):
    reference = build_local_reference(
        [(0.0, 0.0), (length, 0.0)],
        0.0, ego_d, 0.0,
    )

    return search_lateral_lattice(
        build_lateral_lattice(reference)
    )


def curved_path(radius=10.0):
    route = [
        (
            radius * math.sin(i * 0.01),
            radius * (1.0 - math.cos(i * 0.01)),
        )
        for i in range(301)
    ]

    reference = build_local_reference(
        route, 0.0, 0.0, 0.0,
    )

    return search_lateral_lattice(
        build_lateral_lattice(reference)
    )


def test_straight_profile():
    result = build_velocity_profile(
        straight_path(),
        initial_velocity_mps=0.0,
    )

    assert result.valid
    assert result.velocities_mps[0] == 0.0
    assert result.velocities_mps[-1] == pytest.approx(5.0)


def test_profile_sample_count():
    path = straight_path()
    result = build_velocity_profile(path, 0.0)

    assert result.valid

    count = len(path.samples)

    assert len(result.velocities_mps) == count
    assert len(result.distances_m) == count
    assert len(result.curvatures) == count
    assert len(result.steering_angles_rad) == count


def test_initial_velocity_preserved():
    result = build_velocity_profile(
        straight_path(),
        initial_velocity_mps=2.0,
    )

    assert result.valid
    assert result.velocities_mps[0] == 2.0


def test_maximum_velocity():
    result = build_velocity_profile(
        straight_path(),
        0.0,
        limits=VelocityLimits(max_velocity_mps=3.0),
    )

    assert result.valid
    assert max(result.velocities_mps) <= 3.0


def test_acceleration_constraint():
    limits = VelocityLimits()

    result = build_velocity_profile(
        straight_path(),
        0.0,
        limits=limits,
    )

    assert result.valid

    for i in range(len(result.velocities_mps) - 1):
        ds = (
            result.distances_m[i + 1]
            - result.distances_m[i]
        )

        a = (
            result.velocities_mps[i + 1]**2
            - result.velocities_mps[i]**2
        ) / (2.0 * ds)

        assert a <= limits.max_acceleration_mps2 + 1e-8


def test_terminal_stop():
    result = build_velocity_profile(
        straight_path(),
        0.0,
        stop_at_end=True,
    )

    assert result.valid
    assert result.velocities_mps[-1] == 0.0
    assert max(result.velocities_mps) > 0.0


def test_braking_constraint():
    limits = VelocityLimits()

    result = build_velocity_profile(
        straight_path(),
        3.0,
        stop_at_end=True,
        limits=limits,
    )

    assert result.valid

    for i in range(len(result.velocities_mps) - 1):
        ds = (
            result.distances_m[i + 1]
            - result.distances_m[i]
        )

        a = (
            result.velocities_mps[i + 1]**2
            - result.velocities_mps[i]**2
        ) / (2.0 * ds)

        assert a >= -limits.max_deceleration_mps2 - 1e-8


def test_insufficient_braking_distance():
    path = straight_path(length=3.0)

    assert path.valid

    result = build_velocity_profile(
        path,
        initial_velocity_mps=5.0,
        stop_at_end=True,
    )

    assert not result.valid
    assert result.reason == "INSUFFICIENT_BRAKING_DISTANCE"


def test_curvature_velocity_constraint():
    path = curved_path()

    assert path.valid

    limits = VelocityLimits(
        max_velocity_mps=10.0,
    )

    result = build_velocity_profile(
        path,
        0.0,
        limits=limits,
    )

    assert result.valid

    for velocity, curvature in zip(
        result.velocities_mps,
        result.curvatures,
    ):
        assert (
            velocity**2 * abs(curvature)
            <= limits.max_lateral_acceleration_mps2 + 1e-8
        )

    assert min(result.speed_limits_mps) < 10.0


def test_actual_cartesian_distance():
    path = straight_path(ego_d=0.4)

    assert path.valid

    result = build_velocity_profile(path, 0.0)

    assert result.valid

    reference_length = (
        path.samples[-1].s_m
        - path.samples[0].s_m
    )

    assert result.distances_m[-1] > reference_length


def test_invalid_path():
    result = build_velocity_profile(
        LocalPath(False, "NO_GRAPH_PATH"),
        0.0,
    )

    assert not result.valid
    assert result.reason == "INVALID_PATH"


@pytest.mark.parametrize(
    "velocity",
    [-1.0, math.nan, math.inf],
)
def test_invalid_initial_velocity(velocity):
    result = build_velocity_profile(
        straight_path(),
        velocity,
    )

    assert not result.valid
    assert result.reason == "INVALID_INITIAL_VELOCITY"


def test_initial_speed_limit_exceeded():
    result = build_velocity_profile(
        straight_path(),
        6.0,
    )

    assert not result.valid
    assert result.reason == "INITIAL_SPEED_LIMIT_EXCEEDED"


def test_invalid_velocity_limits():
    with pytest.raises(ValueError):
        build_velocity_profile(
            straight_path(),
            0.0,
            limits=VelocityLimits(
                max_deceleration_mps2=0.0
            ),
        )


def test_monotonic_distances():
    result = build_velocity_profile(
        straight_path(),
        0.0,
    )

    assert result.valid
    assert result.distances_m[0] == 0.0

    assert all(
        b > a
        for a, b in zip(
            result.distances_m,
            result.distances_m[1:],
        )
    )


def test_geometry_revalidated():
    path = straight_path()

    samples = list(path.samples)
    samples[10] = replace(
        samples[10],
        y=5.0,
    )

    modified = replace(
        path,
        samples=tuple(samples),
    )

    result = build_velocity_profile(
        modified,
        0.0,
    )

    assert not result.valid
    assert result.reason == "STEERING_LIMIT_EXCEEDED"
