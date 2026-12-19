"""Synthetic trajectory visualization tests."""

import copy
import math

import pytest

from autonomy_interfaces.msg import (
    Trajectory,
    TrajectoryPoint,
)

from visualization_msgs.msg import Marker

from planning_visualization.trajectory_marker_geometry import (
    DISPLAY_FRAME,
    MARKER_IDS,
    Z_OFFSET_M,
    build_trajectory_markers,
    speed_color,
)


def make_trajectory():
    trajectory = Trajectory()

    trajectory.header.frame_id = "carla_world"
    trajectory.header.stamp.sec = 123

    trajectory.trajectory_id = 17
    trajectory.route_id = 6
    trajectory.map_revision = 3

    trajectory.valid = True
    trajectory.confidence = 0.0

    for i, speed in enumerate((0.0, 2.5, 5.0)):
        point = TrajectoryPoint()

        point.pose.position.x = float(i * 5)
        point.pose.position.y = 3.0
        point.pose.position.z = 0.0
        point.pose.orientation.w = 1.0

        point.time_from_start.sec = i * 2

        point.longitudinal_velocity_mps = speed

        trajectory.points.append(point)

    return trajectory


def assert_cleared(result):
    assert len(result.markers) == len(MARKER_IDS)

    assert {
        marker.id for marker in result.markers
    } == set(MARKER_IDS)

    for marker in result.markers:
        assert marker.action == Marker.DELETE
        assert marker.ns == "local_trajectory"
        assert marker.header.frame_id == DISPLAY_FRAME


def test_valid_trajectory_marker_count():
    result = build_trajectory_markers(make_trajectory())

    assert len(result.markers) == 5

    assert {
        marker.id for marker in result.markers
    } == set(MARKER_IDS)

    assert all(
        marker.action == Marker.ADD
        for marker in result.markers
    )


def test_coordinate_reflection():
    result = build_trajectory_markers(make_trajectory())

    line = result.markers[0]

    assert line.type == Marker.LINE_STRIP
    assert line.header.frame_id == DISPLAY_FRAME

    assert [
        (p.x, p.y, p.z) for p in line.points
    ] == pytest.approx([
        (0.0, -3.0, Z_OFFSET_M),
        (5.0, -3.0, Z_OFFSET_M),
        (10.0, -3.0, Z_OFFSET_M),
    ])


def test_source_message_unchanged():
    trajectory = make_trajectory()
    original = copy.deepcopy(trajectory)

    build_trajectory_markers(trajectory)

    assert trajectory == original


def test_line_colors_match_points():
    result = build_trajectory_markers(make_trajectory())

    line = result.markers[0]

    assert len(line.points) == len(line.colors) == 3

    assert line.colors[0] == speed_color(0.0)
    assert line.colors[1] == speed_color(2.5)
    assert line.colors[2] == speed_color(5.0)


def test_velocity_color_endpoints():
    slow = speed_color(0.0)
    fast = speed_color(5.0)

    assert slow.b > slow.r
    assert fast.r > fast.b


def test_velocity_color_clamping():
    assert speed_color(-1.0) == speed_color(0.0)
    assert speed_color(8.0) == speed_color(5.0)


def test_nonfinite_color_input():
    with pytest.raises(ValueError):
        speed_color(math.nan)


def test_sample_markers():
    result = build_trajectory_markers(make_trajectory())

    samples = result.markers[1]

    assert samples.type == Marker.SPHERE_LIST
    assert len(samples.points) == 3
    assert len(samples.colors) == 3

    assert samples.points == result.markers[0].points


def test_endpoint_positions():
    result = build_trajectory_markers(make_trajectory())

    start = result.markers[2]
    end = result.markers[3]

    assert start.type == Marker.SPHERE
    assert end.type == Marker.SPHERE

    assert start.pose.position.x == 0.0
    assert end.pose.position.x == 10.0

    assert start.pose.position.y == -3.0
    assert end.pose.position.y == -3.0


def test_diagnostic_text():
    result = build_trajectory_markers(make_trajectory())

    text = result.markers[4]

    assert text.type == Marker.TEXT_VIEW_FACING

    assert "Route: 6" in text.text
    assert "Trajectory: 17" in text.text
    assert "Points: 3" in text.text
    assert "Duration: 4.00 s" in text.text
    assert "Peak speed: 5.00 m/s" in text.text
    assert "route-only" in text.text


def test_marker_lifetime_and_headers():
    result = build_trajectory_markers(make_trajectory())

    for marker in result.markers:
        assert marker.lifetime.sec == 1
        assert marker.lifetime.nanosec == 0
        assert marker.header.stamp.sec == 123
        assert marker.header.frame_id == DISPLAY_FRAME
        assert marker.pose.orientation.w == 1.0


def test_invalid_trajectory_clears():
    trajectory = make_trajectory()
    trajectory.valid = False

    assert_cleared(
        build_trajectory_markers(trajectory)
    )


def test_empty_trajectory_clears():
    trajectory = make_trajectory()
    trajectory.points = []

    assert_cleared(
        build_trajectory_markers(trajectory)
    )


def test_single_point_clears():
    trajectory = make_trajectory()
    trajectory.points = trajectory.points[:1]

    assert_cleared(
        build_trajectory_markers(trajectory)
    )


def test_wrong_frame_clears():
    trajectory = make_trajectory()
    trajectory.header.frame_id = "wrong_world"

    assert_cleared(
        build_trajectory_markers(trajectory)
    )


def test_nonfinite_position_clears():
    trajectory = make_trajectory()
    trajectory.points[1].pose.position.x = math.nan

    assert_cleared(
        build_trajectory_markers(trajectory)
    )


@pytest.mark.parametrize(
    "speed",
    [-1.0, math.nan, math.inf],
)
def test_invalid_velocity_clears(speed):
    trajectory = make_trajectory()

    trajectory.points[1].longitudinal_velocity_mps = speed

    assert_cleared(
        build_trajectory_markers(trajectory)
    )


def test_nonincreasing_time_clears():
    trajectory = make_trajectory()

    trajectory.points[1].time_from_start.sec = 0

    assert_cleared(
        build_trajectory_markers(trajectory)
    )


def test_nonzero_initial_time_clears():
    trajectory = make_trajectory()

    trajectory.points[0].time_from_start.sec = 1

    assert_cleared(
        build_trajectory_markers(trajectory)
    )
