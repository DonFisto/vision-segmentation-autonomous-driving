import math

import pytest

from local_trajectory_planner.reference_path import (
    build_local_reference,
)

from local_trajectory_planner.lattice_graph import (
    build_centerline_lattice,
    search_lattice,
)

from local_trajectory_planner.vehicle_feasibility import (
    VehicleLimits,
    evaluate_geometry,
)

from local_trajectory_planner.lattice_filter import (
    filter_lattice,
)


def straight_reference():
    return build_local_reference(
        [(0.0, 0.0), (50.0, 0.0)],
        0.0, 0.0, 0.0,
    )


def circular_reference(radius):
    route = [
        (
            radius * math.sin(i * 0.01),
            radius * (1.0 - math.cos(i * 0.01)),
        )
        for i in range(201)
    ]

    return build_local_reference(
        route, 0.0, 0.0, 0.0,
    )


def test_straight_geometry():
    result = evaluate_geometry(
        straight_reference().samples
    )

    assert result.valid
    assert result.max_abs_curvature == pytest.approx(0.0)
    assert result.max_abs_steering_rad == pytest.approx(0.0)


def test_gentle_curve():
    reference = circular_reference(30.0)
    result = evaluate_geometry(reference.samples)

    assert result.valid
    assert result.max_abs_curvature == pytest.approx(
        1.0 / 30.0, rel=0.15
    )


def test_tight_curve():
    reference = circular_reference(2.0)
    result = evaluate_geometry(reference.samples)

    assert not result.valid
    assert result.reason == "STEERING_LIMIT_EXCEEDED"


def test_right_angle_corner():
    reference = build_local_reference(
        [(0.0, 0.0), (10.0, 0.0), (10.0, 20.0)],
        0.0, 0.0, 0.0,
    )

    result = evaluate_geometry(reference.samples)

    assert not result.valid
    assert result.reason == "STEERING_LIMIT_EXCEEDED"


def test_output_sample_count():
    samples = straight_reference().samples
    result = evaluate_geometry(samples)

    assert len(result.curvatures) == len(samples)
    assert len(result.steering_angles) == len(samples)


def test_insufficient_geometry():
    result = evaluate_geometry(
        straight_reference().samples[:2]
    )

    assert not result.valid
    assert result.reason == "INSUFFICIENT_GEOMETRY"


def test_invalid_wheelbase():
    with pytest.raises(ValueError):
        evaluate_geometry(
            straight_reference().samples,
            VehicleLimits(wheelbase_m=0.0),
        )


def test_invalid_steering_limit():
    with pytest.raises(ValueError):
        evaluate_geometry(
            straight_reference().samples,
            VehicleLimits(max_steering_rad=math.pi),
        )


def test_filter_preserves_straight_graph():
    graph = build_centerline_lattice(
        straight_reference()
    )

    result = filter_lattice(graph)

    assert result.graph == graph
    assert not result.rejected_edges


def test_filter_rejects_tight_curve():
    graph = build_centerline_lattice(
        circular_reference(2.0)
    )

    result = filter_lattice(graph)

    assert result.rejected_edges
    assert not search_lattice(result.graph).valid


def test_filtered_graph_search():
    graph = build_centerline_lattice(
        straight_reference()
    )

    filtered = filter_lattice(graph)
    path = search_lattice(filtered.graph)

    assert path.valid
    assert evaluate_geometry(path.samples).valid


def test_corner_at_edge_boundary():
    reference = build_local_reference(
        [(0.0, 0.0), (10.0, 0.0), (10.0, 20.0)],
        0.0, 0.0, 0.0,
    )

    graph = build_centerline_lattice(reference)
    filtered = filter_lattice(graph)
    path = search_lattice(filtered.graph)

    # Individual edges are straight, but their junction
    # contains a sharp corner.
    assert not filtered.rejected_edges
    assert path.valid

    result = evaluate_geometry(path.samples)

    assert not result.valid
    assert result.reason == "STEERING_LIMIT_EXCEEDED"
