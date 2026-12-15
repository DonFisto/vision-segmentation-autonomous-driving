import math

import pytest

from local_trajectory_planner.graph_search import dijkstra


def test_single_path():
    graph = {
        0: [(1, 1.0)],
        1: [(2, 2.0)],
        2: [],
    }

    result = dijkstra(graph, 0, 2)

    assert result.found
    assert result.path == (0, 1, 2)
    assert result.cost == 3.0


def test_selects_lowest_cost_path():
    graph = {
        0: [(1, 1.0), (2, 4.0)],
        1: [(3, 2.0)],
        2: [(3, 1.0)],
        3: [],
    }

    result = dijkstra(graph, 0, 3)

    assert result.found
    assert result.path == (0, 1, 3)
    assert result.cost == 3.0


def test_updates_previous_distance():
    graph = {
        0: [(1, 10.0), (2, 1.0)],
        1: [(3, 1.0)],
        2: [(1, 1.0)],
        3: [],
    }

    result = dijkstra(graph, 0, 3)

    assert result.path == (0, 2, 1, 3)
    assert result.cost == 3.0


def test_disconnected_graph():
    graph = {
        0: [(1, 1.0)],
        1: [],
        2: [],
    }

    result = dijkstra(graph, 0, 2)

    assert not result.found
    assert result.path == ()
    assert math.isinf(result.cost)


def test_start_equals_goal():
    result = dijkstra({0: []}, 0, 0)

    assert result.found
    assert result.path == (0,)
    assert result.cost == 0.0


def test_directed_edges():
    graph = {
        0: [(1, 1.0)],
        1: [],
    }

    assert not dijkstra(graph, 1, 0).found


@pytest.mark.parametrize(
    "cost",
    [-1.0, math.nan, math.inf, -math.inf],
)
def test_invalid_edge_cost(cost):
    graph = {
        0: [(1, cost)],
        1: [],
    }

    with pytest.raises(ValueError):
        dijkstra(graph, 0, 1)


def test_unknown_goal():
    with pytest.raises(ValueError):
        dijkstra({0: []}, 0, 1)


def test_unknown_neighbor():
    graph = {
        0: [(2, 1.0)],
        1: [],
    }

    with pytest.raises(ValueError):
        dijkstra(graph, 0, 1)
