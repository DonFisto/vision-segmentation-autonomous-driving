"""Extract a local reference from an ordered global route."""

from dataclasses import dataclass
import math

from global_route_planner.route_geometry import (
    RouteSample,
    project_point_to_polyline,
    interpolate_polyline_at_s,
)


@dataclass(frozen=True)
class ReferenceConfig:
    horizon_m: float = 20.0
    sample_spacing_m: float = 0.5
    max_projection_distance_m: float = 2.0
    max_heading_error_rad: float = math.pi / 4.0


@dataclass(frozen=True)
class LocalReference:
    valid: bool
    reason: str
    start_s_m: float = 0.0
    end_s_m: float = 0.0
    ego_d_m: float = 0.0
    samples: tuple[RouteSample, ...] = ()


def build_local_reference(
    route_points: list[tuple[float, float]],
    ego_x: float,
    ego_y: float,
    ego_yaw: float,
    config: ReferenceConfig = ReferenceConfig(),
) -> LocalReference:
    """Extract a forward, arc-length-sampled route reference."""

    parameters = (
        config.horizon_m,
        config.sample_spacing_m,
        config.max_projection_distance_m,
        config.max_heading_error_rad,
    )

    if any(
        not math.isfinite(value) or value <= 0.0
        for value in parameters
    ):
        raise ValueError("Invalid reference configuration")

    if not all(
        math.isfinite(value)
        for value in (ego_x, ego_y, ego_yaw)
    ):
        return LocalReference(False, "INVALID_EGO_POSE")

    if len(route_points) < 2:
        return LocalReference(False, "INSUFFICIENT_ROUTE")

    if any(
        not math.isfinite(value)
        for point in route_points
        for value in point
    ):
        return LocalReference(False, "INVALID_ROUTE_GEOMETRY")

    total_length = sum(
        math.hypot(b[0] - a[0], b[1] - a[1])
        for a, b in zip(route_points, route_points[1:])
    )

    if not math.isfinite(total_length) or total_length <= 0.0:
        return LocalReference(False, "DEGENERATE_ROUTE")

    projection = project_point_to_polyline(
        route_points,
        ego_x,
        ego_y,
    )

    if projection.distance_m > config.max_projection_distance_m:
        return LocalReference(False, "EGO_TOO_FAR_FROM_ROUTE")

    heading_difference = ego_yaw - projection.heading_rad

    heading_error = abs(
        math.atan2(
            math.sin(heading_difference),
            math.cos(heading_difference),
        )
    )

    if heading_error > config.max_heading_error_rad:
        return LocalReference(False, "HEADING_MISMATCH")

    start_s = projection.s_m

    end_s = min(
        start_s + config.horizon_m,
        total_length,
    )

    if end_s - start_s <= 1e-6:
        return LocalReference(False, "NO_FORWARD_REFERENCE")

    samples = []

    index = 0

    while True:
        s = start_s + index * config.sample_spacing_m

        if s >= end_s - 1e-9:
            break

        samples.append(
            interpolate_polyline_at_s(route_points, s)
        )

        index += 1

    samples.append(
        interpolate_polyline_at_s(route_points, end_s)
    )

    return LocalReference(
        valid=True,
        reason="OK",
        start_s_m=start_s,
        end_s_m=end_s,
        ego_d_m=projection.d_m,
        samples=tuple(samples),
    )
