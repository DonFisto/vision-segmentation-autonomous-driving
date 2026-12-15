from dataclasses import replace
import math

import pytest

from local_trajectory_planner.reference_path import (
    build_local_reference,
)

from local_trajectory_planner.lateral_lattice import (
    LateralLatticeConfig,
    build_lateral_lattice,
    search_lateral_lattice,
    quintic_transition,
)

from local_trajectory_planner.vehicle_feasibility import (
    evaluate_geometry,
)


def straight_reference(ego_d=0.0):
    return build_local_reference(
        [(0.0, 0.0), (50.0, 0.0)],
        0.0, ego_d, 0.0,
    )


def test_quintic_start():
    d, derivative = quintic_transition(
        0.0, -0.5, 0.5, 5.0
    )

    assert d == pytest.approx(-0.5)
    assert derivative == pytest.approx(0.0)


def test_quintic_end():
    d, derivative = quintic_transition(
        1.0, -0.5, 0.5, 5.0
    )

    assert d == pytest.approx(0.5)
    assert derivative == pytest.approx(0.0)


def test_quintic_midpoint():
    d, derivative = quintic_transition(
        0.5, 0.0, 0.5, 5.0
    )

    assert d == pytest.approx(0.25)
    assert derivative > 0.0


def test_candidate_node_count():
    lattice = build_lateral_lattice(
        straight_reference()
    )

    assert len(lattice.graph.nodes) == 13
    assert len(lattice.terminal_ids) == 3


def test_potential_edge_count():
    lattice = build_lateral_lattice(
        straight_reference()
    )

    assert (
        len(lattice.graph.edges)
        + len(lattice.rejected_edges)
    ) == 30


def test_centerline_preferred():
    lattice = build_lateral_lattice(
        straight_reference()
    )

    path = search_lateral_lattice(lattice)

    assert path.valid
    assert path.cost == pytest.approx(20.0)
    assert all(
        abs(sample.y) < 1e-8
        for sample in path.samples
    )


def test_path_sample_count():
    lattice = build_lateral_lattice(
        straight_reference()
    )

    path = search_lateral_lattice(lattice)

    assert path.valid
    assert len(path.samples) == 41


def test_initial_lateral_displacement():
    lattice = build_lateral_lattice(
        straight_reference(ego_d=0.4)
    )

    path = search_lateral_lattice(lattice)

    assert path.valid
    assert path.samples[0].y == pytest.approx(0.4)
    assert path.samples[-1].y == pytest.approx(0.0)


def test_alternative_path_selection():
    lattice = build_lateral_lattice(
        straight_reference()
    )

    nodes = {
        node.node_id: node
        for node in lattice.graph.nodes
    }

    # Remove the centerline transition from s=5 to s=10.
    remaining_edges = tuple(
        edge
        for edge in lattice.graph.edges
        if not (
            nodes[edge.source_id].s_m == 5.0
            and nodes[edge.target_id].s_m == 10.0
            and nodes[edge.source_id].d_m == 0.0
            and nodes[edge.target_id].d_m == 0.0
        )
    )

    modified = replace(
        lattice,
        graph=replace(
            lattice.graph,
            edges=remaining_edges,
        ),
    )

    path = search_lateral_lattice(modified)

    assert path.valid
    assert path.cost > 20.0

    assert any(
        abs(sample.y) > 0.1
        for sample in path.samples
    )

    assert evaluate_geometry(path.samples).valid


def test_disconnected_lattice():
    lattice = build_lateral_lattice(
        straight_reference()
    )

    modified = replace(
        lattice,
        graph=replace(
            lattice.graph,
            edges=(),
        ),
    )

    path = search_lateral_lattice(modified)

    assert not path.valid
    assert path.reason == "NO_GRAPH_PATH"


def test_nonnegative_edge_costs():
    lattice = build_lateral_lattice(
        straight_reference()
    )

    assert all(
        math.isfinite(edge.cost)
        and edge.cost >= 0.0
        for edge in lattice.graph.edges
    )


def test_invalid_offsets():
    with pytest.raises(ValueError):
        build_lateral_lattice(
            straight_reference(),
            LateralLatticeConfig(
                lateral_offsets_m=(0.0, 0.0)
            ),
        )


def test_negative_cost_weight():
    with pytest.raises(ValueError):
        build_lateral_lattice(
            straight_reference(),
            LateralLatticeConfig(
                lateral_weight=-1.0
            ),
        )


def test_invalid_reference():
    reference = build_local_reference(
        [], 0.0, 0.0, 0.0
    )

    lattice = build_lateral_lattice(reference)
    path = search_lateral_lattice(lattice)

    assert not path.valid
    assert path.reason == "EMPTY_LATTICE"


def test_curved_reference():
    radius = 30.0

    route = [
        (
            radius * math.sin(i * 0.01),
            radius * (1.0 - math.cos(i * 0.01)),
        )
        for i in range(201)
    ]

    reference = build_local_reference(
        route, 0.0, 0.0, 0.0
    )

    lattice = build_lateral_lattice(reference)
    path = search_lateral_lattice(lattice)

    assert path.valid
    assert evaluate_geometry(path.samples).valid
