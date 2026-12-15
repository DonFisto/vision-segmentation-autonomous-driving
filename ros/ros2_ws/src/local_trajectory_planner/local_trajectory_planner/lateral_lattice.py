"""Generate and search a multi-candidate lateral lattice."""

from dataclasses import dataclass
import math

from global_route_planner.route_geometry import RouteSample

from .graph_search import dijkstra
from .reference_path import LocalReference
from .lattice_graph import (
    LatticeConfig,
    LatticeNode,
    LatticeEdge,
    LatticeGraph,
    LocalPath,
    build_centerline_lattice,
)
from .vehicle_feasibility import (
    VehicleLimits,
    evaluate_geometry,
    validate_vehicle_limits,
)
from .lattice_filter import RejectedEdge


@dataclass(frozen=True)
class LateralLatticeConfig:
    layer_spacing_m: float = 5.0
    lateral_offsets_m: tuple[float, ...] = (
        -0.5, 0.0, 0.5
    )
    length_weight: float = 1.0
    lateral_weight: float = 2.0
    curvature_weight: float = 5.0


@dataclass(frozen=True)
class LateralLattice:
    graph: LatticeGraph
    start_id: int
    terminal_ids: tuple[int, ...]
    rejected_edges: tuple[RejectedEdge, ...] = ()


def validate_config(config: LateralLatticeConfig) -> None:
    if (
        not math.isfinite(config.layer_spacing_m)
        or config.layer_spacing_m <= 0.0
    ):
        raise ValueError("Invalid layer spacing")

    offsets = config.lateral_offsets_m

    if not offsets:
        raise ValueError("No lateral candidates")

    if not all(math.isfinite(d) for d in offsets):
        raise ValueError("Non-finite lateral offset")

    if len(set(offsets)) != len(offsets):
        raise ValueError("Duplicate lateral offsets")

    weights = (
        config.length_weight,
        config.lateral_weight,
        config.curvature_weight,
    )

    if any(
        not math.isfinite(w) or w < 0.0
        for w in weights
    ):
        raise ValueError("Invalid edge cost weights")


def quintic_transition(
    u: float,
    d0: float,
    d1: float,
    length: float,
) -> tuple[float, float]:
    """Return lateral displacement and derivative dd/ds."""

    if not math.isfinite(length) or length <= 0.0:
        raise ValueError("Invalid transition length")

    u = min(1.0, max(0.0, u))

    blend = (
        10.0 * u**3
        - 15.0 * u**4
        + 6.0 * u**5
    )

    derivative = (
        30.0 * u**2
        - 60.0 * u**3
        + 30.0 * u**4
    )

    delta = d1 - d0

    return (
        d0 + delta * blend,
        delta * derivative / length,
    )


def offset_sample(
    sample: RouteSample,
    d: float,
    d_prime: float,
    reference_curvature: float,
) -> RouteSample:
    """Convert a lateral candidate into Cartesian geometry."""

    psi = sample.heading_rad

    longitudinal_factor = (
        1.0 - reference_curvature * d
    )

    if longitudinal_factor <= 1e-6:
        raise ValueError("Singular lateral geometry")

    heading = psi + math.atan2(
        d_prime,
        longitudinal_factor,
    )

    heading = math.atan2(
        math.sin(heading),
        math.cos(heading),
    )

    return RouteSample(
        s_m=sample.s_m,
        x=sample.x - d * math.sin(psi),
        y=sample.y + d * math.cos(psi),
        heading_rad=heading,
        segment_index=sample.segment_index,
    )


def build_lateral_lattice(
    reference: LocalReference,
    config: LateralLatticeConfig = LateralLatticeConfig(),
    limits: VehicleLimits = VehicleLimits(),
) -> LateralLattice:
    """Construct candidate motions between adjacent layers."""

    validate_config(config)
    validate_vehicle_limits(limits)

    empty = LateralLattice(
        graph=LatticeGraph(nodes=(), edges=()),
        start_id=-1,
        terminal_ids=(),
    )

    if not reference.valid:
        return empty

    baseline = build_centerline_lattice(
        reference,
        LatticeConfig(
            layer_spacing_m=config.layer_spacing_m
        ),
    )

    if not baseline.edges:
        return empty

    reference_geometry = evaluate_geometry(
        reference.samples,
        limits,
    )

    # Curvature estimates remain useful even if the
    # centerline itself exceeds the steering limit.
    if not reference_geometry.curvatures:
        return empty

    curvature_by_s = {
        sample.s_m: curvature
        for sample, curvature in zip(
            reference.samples,
            reference_geometry.curvatures,
        )
    }

    boundary_samples = [
        baseline.edges[0].samples[0],
        *[edge.samples[-1] for edge in baseline.edges],
    ]

    nodes = []
    layers = []

    for layer_index, sample in enumerate(
        boundary_samples
    ):
        # The initial candidate uses the projected
        # ego lateral displacement.
        offsets = (
            (reference.ego_d_m,)
            if layer_index == 0
            else config.lateral_offsets_m
        )

        layer = []

        for d in offsets:
            try:
                position = offset_sample(
                    sample,
                    d,
                    0.0,
                    curvature_by_s[sample.s_m],
                )
            except ValueError:
                continue

            node = LatticeNode(
                node_id=len(nodes),
                s_m=sample.s_m,
                d_m=d,
                x=position.x,
                y=position.y,
                heading_rad=position.heading_rad,
            )

            nodes.append(node)
            layer.append(node)

        if not layer:
            return empty

        layers.append(layer)

    edges = []
    rejected = []

    for layer_index, reference_edge in enumerate(
        baseline.edges
    ):
        for source in layers[layer_index]:
            for target in layers[layer_index + 1]:

                length = target.s_m - source.s_m

                samples = []
                offsets = []

                try:
                    for sample in reference_edge.samples:
                        u = (
                            sample.s_m - source.s_m
                        ) / length

                        d, d_prime = quintic_transition(
                            u,
                            source.d_m,
                            target.d_m,
                            length,
                        )

                        candidate = offset_sample(
                            sample,
                            d,
                            d_prime,
                            curvature_by_s[sample.s_m],
                        )

                        samples.append(candidate)
                        offsets.append(d)

                except ValueError:
                    rejected.append(
                        RejectedEdge(
                            source.node_id,
                            target.node_id,
                            "SINGULAR_LATERAL_GEOMETRY",
                        )
                    )
                    continue

                geometry = evaluate_geometry(
                    tuple(samples),
                    limits,
                )

                if not geometry.valid:
                    rejected.append(
                        RejectedEdge(
                            source.node_id,
                            target.node_id,
                            geometry.reason,
                        )
                    )
                    continue

                cost = 0.0

                for i in range(len(samples) - 1):
                    a = samples[i]
                    b = samples[i + 1]

                    ds = math.hypot(
                        b.x - a.x,
                        b.y - a.y,
                    )

                    lateral_cost = 0.5 * (
                        offsets[i]**2
                        + offsets[i + 1]**2
                    )

                    curvature_cost = 0.5 * (
                        geometry.curvatures[i]**2
                        + geometry.curvatures[i + 1]**2
                    )

                    cost += ds * (
                        config.length_weight
                        + config.lateral_weight
                        * lateral_cost
                        + config.curvature_weight
                        * curvature_cost
                    )

                edges.append(
                    LatticeEdge(
                        source_id=source.node_id,
                        target_id=target.node_id,
                        cost=cost,
                        samples=tuple(samples),
                    )
                )

    return LateralLattice(
        graph=LatticeGraph(
            nodes=tuple(nodes),
            edges=tuple(edges),
        ),
        start_id=layers[0][0].node_id,
        terminal_ids=tuple(
            node.node_id for node in layers[-1]
        ),
        rejected_edges=tuple(rejected),
    )


def search_lateral_lattice(
    lattice: LateralLattice,
    limits: VehicleLimits = VehicleLimits(),
) -> LocalPath:
    """Select the cheapest screened terminal path."""

    validate_vehicle_limits(limits)

    if not lattice.graph.nodes or not lattice.terminal_ids:
        return LocalPath(False, "EMPTY_LATTICE")

    adjacency = lattice.graph.adjacency()

    edge_lookup = {
        (edge.source_id, edge.target_id): edge
        for edge in lattice.graph.edges
    }

    best = None
    expanded = 0
    connected = False

    for terminal in lattice.terminal_ids:
        result = dijkstra(
            adjacency,
            lattice.start_id,
            terminal,
        )

        expanded += result.expanded_nodes

        if not result.found:
            continue

        connected = True
        samples = []

        for source, target in zip(
            result.path,
            result.path[1:],
        ):
            edge = edge_lookup[(source, target)]

            samples.extend(
                edge.samples if not samples
                else edge.samples[1:]
            )

        geometry = evaluate_geometry(
            tuple(samples),
            limits,
        )

        if not geometry.valid:
            continue

        if best is None or result.cost < best.cost:
            best = LocalPath(
                valid=True,
                reason="OK",
                node_ids=result.path,
                samples=tuple(samples),
                cost=result.cost,
            )

    if best is None:
        return LocalPath(
            valid=False,
            reason=(
                "NO_FEASIBLE_PATH"
                if connected
                else "NO_GRAPH_PATH"
            ),
            expanded_nodes=expanded,
        )

    return LocalPath(
        valid=True,
        reason="OK",
        node_ids=best.node_ids,
        samples=best.samples,
        cost=best.cost,
        expanded_nodes=expanded,
    )
