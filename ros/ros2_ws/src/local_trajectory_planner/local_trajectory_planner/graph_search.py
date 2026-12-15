"""ROS-independent shortest-path search for local planning."""

from dataclasses import dataclass
import heapq
import math


@dataclass(frozen=True)
class SearchResult:
    found: bool
    path: tuple[int, ...]
    cost: float
    expanded_nodes: int


def dijkstra(
    graph: dict[int, list[tuple[int, float]]],
    start: int,
    goal: int,
) -> SearchResult:
    """Find the minimum-cost path in a directed graph."""

    if start not in graph or goal not in graph:
        raise ValueError("Start and goal must exist in the graph")

    for edges in graph.values():
        for neighbor, cost in edges:
            if neighbor not in graph:
                raise ValueError("Edge references an unknown node")

            if not math.isfinite(cost) or cost < 0.0:
                raise ValueError(
                    "Edge costs must be finite and non-negative"
                )

    distances = {start: 0.0}
    parents = {}
    queue = [(0.0, start)]
    expanded_nodes = 0

    while queue:
        current_cost, current = heapq.heappop(queue)

        if current_cost > distances[current]:
            continue

        expanded_nodes += 1

        if current == goal:
            path = [current]

            while current != start:
                current = parents[current]
                path.append(current)

            path.reverse()

            return SearchResult(
                found=True,
                path=tuple(path),
                cost=current_cost,
                expanded_nodes=expanded_nodes,
            )

        for neighbor, edge_cost in graph[current]:
            candidate_cost = current_cost + edge_cost

            if candidate_cost < distances.get(
                neighbor, math.inf
            ):
                distances[neighbor] = candidate_cost
                parents[neighbor] = current

                heapq.heappush(
                    queue, (candidate_cost, neighbor)
                )

    return SearchResult(
        found=False,
        path=(),
        cost=math.inf,
        expanded_nodes=expanded_nodes,
    )
