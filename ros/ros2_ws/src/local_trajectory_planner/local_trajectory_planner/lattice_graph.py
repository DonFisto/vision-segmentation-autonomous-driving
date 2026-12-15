"""Build and search a forward-directed local planning graph."""

from dataclasses import dataclass
import math

from global_route_planner.route_geometry import RouteSample

from .graph_search import dijkstra
from .reference_path import LocalReference


@dataclass(frozen=True)
class LatticeConfig:
    layer_spacing_m: float = 5.0


@dataclass(frozen=True)
class LatticeNode:
    node_id: int
    s_m: float
    d_m: float
    x: float
    y: float
    heading_rad: float


@dataclass(frozen=True)
class LatticeEdge:
    source_id: int
    target_id: int
    cost: float
    samples: tuple[RouteSample, ...]


@dataclass(frozen=True)
class LatticeGraph:
    nodes: tuple[LatticeNode, ...]
    edges: tuple[LatticeEdge, ...]

    def adjacency(self) -> dict[int, list[tuple[int, float]]]:
        graph = {
            node.node_id: []
            for node in self.nodes
        }

        for edge in self.edges:
            graph[edge.source_id].append(
                (edge.target_id, edge.cost)
            )

        return graph


@dataclass(frozen=True)
class LocalPath:
    valid: bool
    reason: str
    node_ids: tuple[int, ...] = ()
    samples: tuple[RouteSample, ...] = ()
    cost: float = math.inf
    expanded_nodes: int = 0


def build_centerline_lattice(
    reference: LocalReference,
    config: LatticeConfig = LatticeConfig(),
) -> LatticeGraph:
    """Group reference samples into forward graph edges."""

    spacing = config.layer_spacing_m

    if not math.isfinite(spacing) or spacing <= 0.0:
        raise ValueError("Invalid lattice layer spacing")

    if not reference.valid or len(reference.samples) < 2:
        return LatticeGraph(nodes=(), edges=())

    samples = reference.samples

    for sample in samples:
        if not all(math.isfinite(value) for value in (
            sample.s_m,
            sample.x,
            sample.y,
            sample.heading_rad,
        )):
            raise ValueError("Non-finite reference sample")

    if any(
        b.s_m <= a.s_m
        for a, b in zip(samples, samples[1:])
    ):
        raise ValueError(
            "Reference arc length must increase strictly"
        )

    layer_indices = [0]

    for index in range(1, len(samples)):
        previous = layer_indices[-1]

        distance = (
            samples[index].s_m
            - samples[previous].s_m
        )

        if distance >= spacing - 1e-9:
            layer_indices.append(index)

    # Always retain the end of the planning horizon.
    if layer_indices[-1] != len(samples) - 1:
        layer_indices.append(len(samples) - 1)

    nodes = []

    for node_id, sample_index in enumerate(layer_indices):
        sample = samples[sample_index]

        nodes.append(
            LatticeNode(
                node_id=node_id,
                s_m=sample.s_m,
                d_m=0.0,
                x=sample.x,
                y=sample.y,
                heading_rad=sample.heading_rad,
            )
        )

    edges = []

    for node_id in range(len(nodes) - 1):
        start_index = layer_indices[node_id]
        end_index = layer_indices[node_id + 1]

        edge_samples = samples[
            start_index:end_index + 1
        ]

        cost = (
            edge_samples[-1].s_m
            - edge_samples[0].s_m
        )

        edges.append(
            LatticeEdge(
                source_id=node_id,
                target_id=node_id + 1,
                cost=cost,
                samples=edge_samples,
            )
        )

    return LatticeGraph(
        nodes=tuple(nodes),
        edges=tuple(edges),
    )


def search_lattice(graph: LatticeGraph) -> LocalPath:
    """Find a graph path and recover its detailed geometry."""

    if len(graph.nodes) < 2:
        return LocalPath(False, "EMPTY_LATTICE")

    start = graph.nodes[0].node_id
    goal = graph.nodes[-1].node_id

    result = dijkstra(
        graph.adjacency(),
        start,
        goal,
    )

    if not result.found:
        return LocalPath(
            valid=False,
            reason="NO_GRAPH_PATH",
            expanded_nodes=result.expanded_nodes,
        )

    edge_lookup = {
        (edge.source_id, edge.target_id): edge
        for edge in graph.edges
    }

    path_samples = []

    for source, target in zip(
        result.path, result.path[1:]
    ):
        edge = edge_lookup[(source, target)]

        if not path_samples:
            path_samples.extend(edge.samples)
        else:
            # Consecutive edges share their boundary sample.
            path_samples.extend(edge.samples[1:])

    return LocalPath(
        valid=True,
        reason="OK",
        node_ids=result.path,
        samples=tuple(path_samples),
        cost=result.cost,
        expanded_nodes=result.expanded_nodes,
    )
