"""Build a time-parameterized local trajectory."""

from dataclasses import dataclass
import math

from .lattice_graph import LocalPath
from .vehicle_feasibility import VehicleLimits
from .velocity_profile import (
    VelocityLimits,
    build_velocity_profile,
)


@dataclass(frozen=True)
class TrajectoryState:
    time_from_start_s: float
    distance_m: float
    x: float
    y: float
    heading_rad: float
    longitudinal_velocity_mps: float
    longitudinal_acceleration_mps2: float
    curvature: float
    steering_angle_rad: float


@dataclass(frozen=True)
class LocalTrajectory:
    valid: bool
    reason: str
    points: tuple[TrajectoryState, ...] = ()
    duration_s: float = 0.0
    length_m: float = 0.0


def build_trajectory(
    path: LocalPath,
    initial_velocity_mps: float,
    stop_at_end: bool = False,
    velocity_limits: VelocityLimits = VelocityLimits(),
    vehicle_limits: VehicleLimits = VehicleLimits(),
) -> LocalTrajectory:
    """Convert a spatial path into a timed trajectory."""

    profile = build_velocity_profile(
        path=path,
        initial_velocity_mps=initial_velocity_mps,
        stop_at_end=stop_at_end,
        limits=velocity_limits,
        vehicle_limits=vehicle_limits,
    )

    if not profile.valid:
        return LocalTrajectory(
            False,
            profile.reason,
        )

    samples = path.samples
    distances = profile.distances_m
    velocities = profile.velocities_mps

    times = [0.0]
    accelerations = []

    for i in range(len(samples) - 1):
        ds = distances[i + 1] - distances[i]

        v0 = velocities[i]
        v1 = velocities[i + 1]

        if not math.isfinite(ds) or ds <= 0.0:
            return LocalTrajectory(
                False,
                "INVALID_SEGMENT_DISTANCE",
            )

        if v0 + v1 <= 1e-9:
            return LocalTrajectory(
                False,
                "ZERO_SPEED_SEGMENT",
            )

        dt = 2.0 * ds / (v0 + v1)

        if not math.isfinite(dt) or dt <= 0.0:
            return LocalTrajectory(
                False,
                "INVALID_SEGMENT_DURATION",
            )

        acceleration = (v1 - v0) / dt

        if not math.isfinite(acceleration):
            return LocalTrajectory(
                False,
                "NONFINITE_ACCELERATION",
            )

        if (
            acceleration
            > velocity_limits.max_acceleration_mps2 + 1e-8
        ):
            return LocalTrajectory(
                False,
                "ACCELERATION_LIMIT_EXCEEDED",
            )

        if (
            acceleration
            < -velocity_limits.max_deceleration_mps2 - 1e-8
        ):
            return LocalTrajectory(
                False,
                "DECELERATION_LIMIT_EXCEEDED",
            )

        next_time = times[-1] + dt

        if (
            not math.isfinite(next_time)
            or next_time <= times[-1]
        ):
            return LocalTrajectory(
                False,
                "INVALID_CUMULATIVE_TIME",
            )

        times.append(next_time)
        accelerations.append(acceleration)

    # Acceleration describes the outgoing segment.
    # No outgoing segment exists at the final point.
    accelerations.append(0.0)

    points = []

    for i, sample in enumerate(samples):
        points.append(
            TrajectoryState(
                time_from_start_s=times[i],
                distance_m=distances[i],
                x=sample.x,
                y=sample.y,
                heading_rad=sample.heading_rad,
                longitudinal_velocity_mps=velocities[i],
                longitudinal_acceleration_mps2=(
                    accelerations[i]
                ),
                curvature=profile.curvatures[i],
                steering_angle_rad=(
                    profile.steering_angles_rad[i]
                ),
            )
        )

    return LocalTrajectory(
        valid=True,
        reason="OK",
        points=tuple(points),
        duration_s=times[-1],
        length_m=distances[-1],
    )
