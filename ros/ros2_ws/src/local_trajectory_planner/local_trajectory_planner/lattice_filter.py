"""Screen lattice edges using vehicle geometry constraints."""

from dataclasses import dataclass

from .lattice_graph import LatticeGraph
from .vehicle_feasibility import (
    VehicleLimits,
    evaluate_geometry,
    validate_vehicle_limits,
)


@dataclass(frozen=True)
class RejectedEdge:
    source_id: int
    target_id: int
    reason: str


@dataclass(frozen=True)
class FilterResult:
    graph: LatticeGraph
    rejected_edges: tuple[RejectedEdge, ...]


def filter_lattice(
    graph: LatticeGraph,
    limits: VehicleLimits = VehicleLimits(),
) -> FilterResult:
    """Remove edges failing discrete geometry checks."""

    validate_vehicle_limits(limits)

    accepted = []
    rejected = []

    for edge in graph.edges:
        result = evaluate_geometry(
            edge.samples,
            limits,
        )

        if result.valid:
            accepted.append(edge)
        else:
            rejected.append(
                RejectedEdge(
                    source_id=edge.source_id,
                    target_id=edge.target_id,
                    reason=result.reason,
                )
            )

    return FilterResult(
        graph=LatticeGraph(
            nodes=graph.nodes,
            edges=tuple(accepted),
        ),
        rejected_edges=tuple(rejected),
    )
