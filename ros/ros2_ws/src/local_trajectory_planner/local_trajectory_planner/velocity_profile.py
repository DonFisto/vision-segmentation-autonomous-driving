"""Compute a constrained velocity profile along a local path."""

from dataclasses import dataclass
import math

from .lattice_graph import LocalPath
from .vehicle_feasibility import (
    VehicleLimits,
    evaluate_geometry,
)


@dataclass(frozen=True)
class VelocityLimits:
    max_velocity_mps: float = 5.0
    max_acceleration_mps2: float = 1.5
    max_deceleration_mps2: float = 2.0
    max_lateral_acceleration_mps2: float = 2.0


@dataclass(frozen=True)
class VelocityProfile:
    valid: bool
    reason: str
    distances_m: tuple[float, ...] = ()
    velocities_mps: tuple[float, ...] = ()
    speed_limits_mps: tuple[float, ...] = ()
    curvatures: tuple[float, ...] = ()
    steering_angles_rad: tuple[float, ...] = ()


def validate_velocity_limits(
    limits: VelocityLimits,
) -> None:
    values = (
        limits.max_velocity_mps,
        limits.max_acceleration_mps2,
        limits.max_deceleration_mps2,
        limits.max_lateral_acceleration_mps2,
    )

    if any(
        not math.isfinite(value) or value <= 0.0
        for value in values
    ):
        raise ValueError("Invalid velocity limits")


def build_velocity_profile(
    path: LocalPath,
    initial_velocity_mps: float,
    stop_at_end: bool = False,
    limits: VelocityLimits = VelocityLimits(),
    vehicle_limits: VehicleLimits = VehicleLimits(),
) -> VelocityProfile:
    """Apply local speed limits and forward-backward passes."""

    validate_velocity_limits(limits)

    if not path.valid:
        return VelocityProfile(False, "INVALID_PATH")

    if (
        not math.isfinite(initial_velocity_mps)
        or initial_velocity_mps < 0.0
    ):
        return VelocityProfile(
            False, "INVALID_INITIAL_VELOCITY"
        )

    samples = path.samples

    geometry = evaluate_geometry(
        samples,
        vehicle_limits,
    )

    if not geometry.valid:
        return VelocityProfile(
            False,
            geometry.reason,
        )

    # Actual Cartesian distance along the selected path.
    distances = [0.0]
    segment_lengths = []

    for a, b in zip(samples, samples[1:]):
        ds = math.hypot(
            b.x - a.x,
            b.y - a.y,
        )

        if not math.isfinite(ds) or ds <= 1e-8:
            return VelocityProfile(
                False, "INVALID_PATH_DISTANCE"
            )

        segment_lengths.append(ds)
        distances.append(distances[-1] + ds)

    # Curvature-dependent local velocity limits.
    speed_limits = []

    for curvature in geometry.curvatures:
        k = abs(curvature)

        if k <= 1e-9:
            speed_limit = limits.max_velocity_mps
        else:
            speed_limit = min(
                limits.max_velocity_mps,
                math.sqrt(
                    limits.max_lateral_acceleration_mps2
                    / k
                ),
            )

        speed_limits.append(speed_limit)

    if initial_velocity_mps > speed_limits[0] + 1e-9:
        return VelocityProfile(
            False, "INITIAL_SPEED_LIMIT_EXCEEDED"
        )

    velocities = list(speed_limits)
    velocities[0] = initial_velocity_mps

    # Forward pass: acceleration constraints.
    for i, ds in enumerate(segment_lengths):
        reachable = math.sqrt(
            velocities[i]**2
            + 2.0
            * limits.max_acceleration_mps2
            * ds
        )

        velocities[i + 1] = min(
            velocities[i + 1],
            reachable,
        )

    # Only require a stop when explicitly requested.
    if stop_at_end:
        velocities[-1] = 0.0

    # Backward pass: braking constraints.
    for i in range(len(segment_lengths) - 1, -1, -1):
        ds = segment_lengths[i]

        reachable = math.sqrt(
            velocities[i + 1]**2
            + 2.0
            * limits.max_deceleration_mps2
            * ds
        )

        velocities[i] = min(
            velocities[i],
            reachable,
        )

    # Never silently modify the measured initial speed.
    if velocities[0] < initial_velocity_mps - 1e-9:
        return VelocityProfile(
            False, "INSUFFICIENT_BRAKING_DISTANCE"
        )

    velocities[0] = initial_velocity_mps

    # Reject positive-distance segments with no motion.
    for a, b in zip(velocities, velocities[1:]):
        if a + b <= 1e-9:
            return VelocityProfile(
                False, "ZERO_SPEED_SEGMENT"
            )

    return VelocityProfile(
        valid=True,
        reason="OK",
        distances_m=tuple(distances),
        velocities_mps=tuple(velocities),
        speed_limits_mps=tuple(speed_limits),
        curvatures=geometry.curvatures,
        steering_angles_rad=geometry.steering_angles,
    )
