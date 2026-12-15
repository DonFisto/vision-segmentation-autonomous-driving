"""Tests for ROS2 trajectory message conversion."""

from dataclasses import replace
import math

import pytest

from builtin_interfaces.msg import Time

from local_trajectory_planner.reference_path import (
    build_local_reference,
)

from local_trajectory_planner.lateral_lattice import (
    build_lateral_lattice,
    search_lateral_lattice,
)

from local_trajectory_planner.trajectory_builder import (
    LocalTrajectory,
    build_trajectory,
)

from local_trajectory_planner.trajectory_message_adapter import (
    build_trajectory_message,
    duration_to_nanoseconds,
)


def sample_trajectory():
    reference = build_local_reference(
        [(0.0, 0.0), (50.0, 0.0)],
        0.0, 0.0, 0.0,
    )

    path = search_lateral_lattice(
        build_lateral_lattice(reference)
    )

    trajectory = build_trajectory(path, 0.0)

    assert trajectory.valid

    return trajectory


def convert(trajectory):
    return build_trajectory_message(
        trajectory=trajectory,
        trajectory_id=7,
        route_id=12,
        map_revision=3,
        stamp=Time(sec=100, nanosec=500),
    )


def test_valid_message():
    message = convert(sample_trajectory())

    assert message.valid
    assert len(message.points) == 41


def test_message_identity():
    message = convert(sample_trajectory())

    assert message.trajectory_id == 7
    assert message.route_id == 12
    assert message.map_revision == 3


def test_message_header():
    message = convert(sample_trajectory())

    assert message.header.frame_id == "carla_world"
    assert message.header.stamp.sec == 100
    assert message.header.stamp.nanosec == 500


def test_invalid_trajectory():
    message = convert(
        LocalTrajectory(False, "NO_GRAPH_PATH")
    )

    assert not message.valid
    assert len(message.points) == 0
    assert message.confidence == 0.0


def test_confidence_not_invented():
    message = convert(sample_trajectory())

    assert message.confidence == 0.0


def test_initial_duration():
    message = convert(sample_trajectory())

    duration = message.points[0].time_from_start

    assert duration.sec == 0
    assert duration.nanosec == 0


def test_duration_ordering():
    message = convert(sample_trajectory())

    times = [
        p.time_from_start.sec * 1_000_000_000
        + p.time_from_start.nanosec
        for p in message.points
    ]

    assert all(
        b > a for a, b in zip(times, times[1:])
    )


def test_duration_conversion():
    assert duration_to_nanoseconds(1.25) == 1_250_000_000


def test_duration_rounding():
    assert duration_to_nanoseconds(0.9999999999) == 1_000_000_000


@pytest.mark.parametrize(
    "duration",
    [-1.0, math.nan, math.inf],
)
def test_invalid_duration(duration):
    with pytest.raises(ValueError):
        duration_to_nanoseconds(duration)


def test_duration_overflow():
    with pytest.raises(ValueError):
        duration_to_nanoseconds(2_147_483_648.0)


def test_position_preserved():
    trajectory = sample_trajectory()
    message = convert(trajectory)

    for state, point in zip(
        trajectory.points, message.points
    ):
        assert point.pose.position.x == state.x
        assert point.pose.position.y == state.y
        assert point.pose.position.z == 0.0


def test_velocity_preserved():
    trajectory = sample_trajectory()
    message = convert(trajectory)

    for state, point in zip(
        trajectory.points, message.points
    ):
        assert point.longitudinal_velocity_mps == pytest.approx(
            state.longitudinal_velocity_mps,
            abs=1e-6,
        )


def test_acceleration_preserved():
    trajectory = sample_trajectory()
    message = convert(trajectory)

    for state, point in zip(
        trajectory.points, message.points
    ):
        assert point.longitudinal_acceleration_mps2 == pytest.approx(
            state.longitudinal_acceleration_mps2,
            abs=1e-6,
        )


def test_quaternion_conversion():
    trajectory = sample_trajectory()

    points = list(trajectory.points)

    points[0] = replace(
        points[0],
        heading_rad=math.pi / 2.0,
    )

    trajectory = replace(
        trajectory,
        points=tuple(points),
    )

    message = convert(trajectory)
    q = message.points[0].pose.orientation

    assert q.x == 0.0
    assert q.y == 0.0
    assert q.z == pytest.approx(math.sqrt(0.5))
    assert q.w == pytest.approx(math.sqrt(0.5))


def test_nonfinite_state_rejected():
    trajectory = sample_trajectory()
    points = list(trajectory.points)

    points[0] = replace(points[0], x=math.nan)

    trajectory = replace(
        trajectory,
        points=tuple(points),
    )

    with pytest.raises(ValueError):
        convert(trajectory)


def test_duplicate_time_rejected():
    trajectory = sample_trajectory()
    points = list(trajectory.points)

    points[1] = replace(
        points[1],
        time_from_start_s=0.0,
    )

    trajectory = replace(
        trajectory,
        points=tuple(points),
    )

    with pytest.raises(ValueError):
        convert(trajectory)


def test_empty_valid_trajectory_rejected():
    with pytest.raises(ValueError):
        convert(LocalTrajectory(True, "OK"))
