from dataclasses import replace
import math

import pytest

from local_trajectory_planner.reference_path import (
    LocalReference,
    build_local_reference,
)

from local_trajectory_planner.lattice_graph import (
    LatticeConfig,
    build_centerline_lattice,
    search_lattice,
)


def straight_reference():
    return build_local_reference(
        [(0.0, 0.0), (50.0, 0.0)],
        5.0, 0.0, 0.0,
    )


def test_centerline_node_count():
    graph = build_centerline_lattice(
        straight_reference()
    )

    assert len(graph.nodes) == 5
    assert len(graph.edges) == 4


def test_node_coordinates():
    graph = build_centerline_lattice(
        straight_reference()
    )

    assert [n.s_m for n in graph.nodes] == pytest.approx(
        [5.0, 10.0, 15.0, 20.0, 25.0]
    )

    assert all(n.d_m == 0.0 for n in graph.nodes)


def test_graph_adjacency():
    graph = build_centerline_lattice(
        straight_reference()
    )

    assert graph.adjacency() == {
        0: [(1, 5.0)],
        1: [(2, 5.0)],
        2: [(3, 5.0)],
        3: [(4, 5.0)],
        4: [],
    }


def test_edge_geometry_preserved():
    graph = build_centerline_lattice(
        straight_reference()
    )

    assert all(
        len(edge.samples) == 11
        for edge in graph.edges
    )


def test_dijkstra_integration():
    graph = build_centerline_lattice(
        straight_reference()
    )

    result = search_lattice(graph)

    assert result.valid
    assert result.node_ids == (0, 1, 2, 3, 4)
    assert result.cost == pytest.approx(20.0)
    assert result.expanded_nodes == 5


def test_reconstructed_path_matches_reference():
    reference = straight_reference()
    graph = build_centerline_lattice(reference)
    result = search_lattice(graph)

    assert result.samples == reference.samples
    assert len(result.samples) == 41


def test_short_horizon():
    reference = build_local_reference(
        [(0.0, 0.0), (50.0, 0.0)],
        47.0, 0.0, 0.0,
    )

    graph = build_centerline_lattice(reference)
    result = search_lattice(graph)

    assert len(graph.nodes) == 2
    assert len(graph.edges) == 1
    assert result.valid
    assert result.cost == pytest.approx(3.0)


def test_partial_final_layer():
    reference = build_local_reference(
        [(0.0, 0.0), (50.0, 0.0)],
        38.0, 0.0, 0.0,
    )

    graph = build_centerline_lattice(reference)

    assert [e.cost for e in graph.edges] == pytest.approx(
        [5.0, 5.0, 2.0]
    )


def test_curved_reference_preserved():
    radius = 30.0

    route = [
        (
            radius * math.sin(i * 0.02),
            radius * (1.0 - math.cos(i * 0.02)),
        )
        for i in range(101)
    ]

    reference = build_local_reference(
        route, 0.0, 0.0, 0.0
    )

    graph = build_centerline_lattice(reference)
    result = search_lattice(graph)

    assert result.valid
    assert result.samples == reference.samples
    assert result.samples[-1].y > 0.0


def test_invalid_reference():
    graph = build_centerline_lattice(
        LocalReference(False, "INVALID_ROUTE")
    )

    result = search_lattice(graph)

    assert not result.valid
    assert result.reason == "EMPTY_LATTICE"


def test_disconnected_lattice():
    graph = build_centerline_lattice(
        straight_reference()
    )

    disconnected = replace(
        graph,
        edges=graph.edges[:-1],
    )

    result = search_lattice(disconnected)

    assert not result.valid
    assert result.reason == "NO_GRAPH_PATH"


@pytest.mark.parametrize(
    "spacing",
    [0.0, -1.0, math.nan, math.inf],
)
def test_invalid_layer_spacing(spacing):
    with pytest.raises(ValueError):
        build_centerline_lattice(
            straight_reference(),
            LatticeConfig(layer_spacing_m=spacing),
        )


def test_non_monotonic_reference():
    reference = straight_reference()

    invalid = replace(
        reference,
        samples=tuple(reversed(reference.samples)),
    )

    with pytest.raises(ValueError):
        build_centerline_lattice(invalid)
