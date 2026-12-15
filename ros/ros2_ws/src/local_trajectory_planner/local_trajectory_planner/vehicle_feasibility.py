"""Discrete geometric feasibility checks for local paths."""

from dataclasses import dataclass
import math

from global_route_planner.route_geometry import RouteSample


@dataclass(frozen=True)
class VehicleLimits:
    wheelbase_m: float = 2.8
    max_steering_rad: float = math.radians(30.0)

    @property
    def max_curvature(self) -> float:
        return (
            math.tan(self.max_steering_rad)
            / self.wheelbase_m
        )


@dataclass(frozen=True)
class FeasibilityResult:
    valid: bool
    reason: str
    curvatures: tuple[float, ...] = ()
    steering_angles: tuple[float, ...] = ()
    max_abs_curvature: float = 0.0
    max_abs_steering_rad: float = 0.0


def validate_vehicle_limits(limits: VehicleLimits) -> None:
    if (
        not math.isfinite(limits.wheelbase_m)
        or limits.wheelbase_m <= 0.0
    ):
        raise ValueError("Invalid wheelbase")

    if (
        not math.isfinite(limits.max_steering_rad)
        or not 0.0 < limits.max_steering_rad < math.pi / 2
    ):
        raise ValueError("Invalid maximum steering angle")


def signed_curvature(
    a: RouteSample,
    b: RouteSample,
    c: RouteSample,
) -> float:
    """Estimate signed curvature using three positions."""

    ux = b.x - a.x
    uy = b.y - a.y

    vx = c.x - b.x
    vy = c.y - b.y

    ab = math.hypot(ux, uy)
    bc = math.hypot(vx, vy)
    ac = math.hypot(c.x - a.x, c.y - a.y)

    if min(ab, bc, ac) <= 1e-8:
        raise ValueError("Degenerate curvature geometry")

    cross = ux * vy - uy * vx

    return 2.0 * cross / (ab * bc * ac)


def evaluate_geometry(
    samples: tuple[RouteSample, ...],
    limits: VehicleLimits = VehicleLimits(),
) -> FeasibilityResult:
    """Screen sampled path geometry against steering limits."""

    validate_vehicle_limits(limits)

    if len(samples) < 3:
        return FeasibilityResult(
            False, "INSUFFICIENT_GEOMETRY"
        )

    for sample in samples:
        if not all(math.isfinite(value) for value in (
            sample.s_m,
            sample.x,
            sample.y,
            sample.heading_rad,
        )):
            return FeasibilityResult(
                False, "NONFINITE_GEOMETRY"
            )

    for a, b in zip(samples, samples[1:]):
        if b.s_m <= a.s_m:
            return FeasibilityResult(
                False, "NONMONOTONIC_GEOMETRY"
            )

        if math.hypot(b.x - a.x, b.y - a.y) <= 1e-8:
            return FeasibilityResult(
                False, "DEGENERATE_GEOMETRY"
            )

    interior = []

    for a, b, c in zip(
        samples, samples[1:], samples[2:]
    ):
        try:
            curvature = signed_curvature(a, b, c)
        except ValueError:
            return FeasibilityResult(
                False, "DEGENERATE_GEOMETRY"
            )

        if not math.isfinite(curvature):
            return FeasibilityResult(
                False, "NONFINITE_CURVATURE"
            )

        interior.append(curvature)

    # Approximate endpoint curvature using nearest estimate.
    curvatures = (
        interior[0],
        *interior,
        interior[-1],
    )

    steering = tuple(
        math.atan(limits.wheelbase_m * k)
        for k in curvatures
    )

    max_curvature = max(abs(k) for k in curvatures)
    max_steering = max(abs(delta) for delta in steering)

    valid = (
        max_steering
        <= limits.max_steering_rad + 1e-9
    )

    return FeasibilityResult(
        valid=valid,
        reason=(
            "OK" if valid else "STEERING_LIMIT_EXCEEDED"
        ),
        curvatures=curvatures,
        steering_angles=steering,
        max_abs_curvature=max_curvature,
        max_abs_steering_rad=max_steering,
    )
