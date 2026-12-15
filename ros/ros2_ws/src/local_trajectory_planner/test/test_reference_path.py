import math

import pytest

from local_trajectory_planner.reference_path import (
    ReferenceConfig,
    build_local_reference,
)


STRAIGHT_ROUTE = [(0.0, 0.0), (50.0, 0.0)]


def test_straight_reference():
    result = build_local_reference(
        STRAIGHT_ROUTE, 5.0, 0.0, 0.0
    )

    assert result.valid
    assert result.start_s_m == pytest.approx(5.0)
    assert result.end_s_m == pytest.approx(25.0)
    assert len(result.samples) == 41

    assert result.samples[0].x == pytest.approx(5.0)
    assert result.samples[-1].x == pytest.approx(25.0)


def test_lateral_projection():
    result = build_local_reference(
        STRAIGHT_ROUTE, 5.0, 0.5, 0.0
    )

    assert result.valid
    assert result.ego_d_m == pytest.approx(0.5)
    assert result.samples[0].y == pytest.approx(0.0)


def test_horizon_clipped_at_route_end():
    result = build_local_reference(
        STRAIGHT_ROUTE, 45.0, 0.0, 0.0
    )

    assert result.valid
    assert result.end_s_m == pytest.approx(50.0)
    assert len(result.samples) == 11


def test_duplicate_route_points():
    route = [
        (0.0, 0.0),
        (0.0, 0.0),
        (10.0, 0.0),
        (10.0, 0.0),
        (30.0, 0.0),
    ]

    result = build_local_reference(
        route, 0.0, 0.0, 0.0
    )

    assert result.valid

    distances = [sample.s_m for sample in result.samples]

    assert all(
        b > a for a, b in zip(distances, distances[1:])
    )


def test_curved_reference():
    radius = 30.0

    route = [
        (
            radius * math.sin(i * 0.02),
            radius * (1.0 - math.cos(i * 0.02)),
        )
        for i in range(101)
    ]

    result = build_local_reference(
        route, 0.0, 0.0, 0.0
    )

    assert result.valid
    assert result.samples[-1].y > 0.0

    assert result.samples[-1].heading_rad > (
        result.samples[0].heading_rad
    )


def test_ego_too_far_from_route():
    result = build_local_reference(
        STRAIGHT_ROUTE, 5.0, 10.0, 0.0
    )

    assert not result.valid
    assert result.reason == "EGO_TOO_FAR_FROM_ROUTE"


def test_reversed_heading():
    result = build_local_reference(
        STRAIGHT_ROUTE, 5.0, 0.0, math.pi
    )

    assert not result.valid
    assert result.reason == "HEADING_MISMATCH"


def test_empty_route():
    result = build_local_reference([], 0.0, 0.0, 0.0)

    assert not result.valid
    assert result.reason == "INSUFFICIENT_ROUTE"


def test_degenerate_route():
    result = build_local_reference(
        [(0.0, 0.0), (0.0, 0.0)],
        0.0, 0.0, 0.0
    )

    assert not result.valid
    assert result.reason == "DEGENERATE_ROUTE"


def test_ego_at_route_end():
    result = build_local_reference(
        STRAIGHT_ROUTE, 50.0, 0.0, 0.0
    )

    assert not result.valid
    assert result.reason == "NO_FORWARD_REFERENCE"


def test_invalid_ego_pose():
    result = build_local_reference(
        STRAIGHT_ROUTE, math.nan, 0.0, 0.0
    )

    assert not result.valid
    assert result.reason == "INVALID_EGO_POSE"


def test_invalid_route_geometry():
    result = build_local_reference(
        [(0.0, 0.0), (math.nan, 0.0)],
        0.0, 0.0, 0.0
    )

    assert not result.valid
    assert result.reason == "INVALID_ROUTE_GEOMETRY"


def test_non_multiple_sampling_interval():
    config = ReferenceConfig(
        horizon_m=2.3,
        sample_spacing_m=1.0,
    )

    result = build_local_reference(
        STRAIGHT_ROUTE, 0.0, 0.0, 0.0, config
    )

    assert result.valid

    assert [s.s_m for s in result.samples] == pytest.approx(
        [0.0, 1.0, 2.0, 2.3]
    )


def test_invalid_configuration():
    with pytest.raises(ValueError):
        build_local_reference(
            STRAIGHT_ROUTE,
            0.0, 0.0, 0.0,
            ReferenceConfig(sample_spacing_m=0.0),
        )
