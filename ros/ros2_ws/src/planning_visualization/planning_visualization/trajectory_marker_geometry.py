"""Convert planned trajectories into diagnostic visualization markers."""

import copy
import math

from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray


SOURCE_FRAME = "carla_world"
DISPLAY_FRAME = "carla_world_viz"

Z_OFFSET_M = 0.35
MAX_DISPLAY_SPEED_MPS = 5.0
LIFETIME_NS = 1_000_000_000

NAMESPACE = "local_trajectory"

LINE_ID = 0
SAMPLES_ID = 1
START_ID = 2
END_ID = 3
TEXT_ID = 4

MARKER_IDS = (
    LINE_ID,
    SAMPLES_ID,
    START_ID,
    END_ID,
    TEXT_ID,
)


def speed_color(speed_mps):
    """Map absolute speed to a fixed blue-to-red color scale."""

    if not math.isfinite(speed_mps):
        raise ValueError("Nonfinite velocity")

    u = min(
        1.0,
        max(0.0, speed_mps / MAX_DISPLAY_SPEED_MPS),
    )

    stops = (
        (0.15, 0.39, 0.92),
        (0.02, 0.71, 0.83),
        (0.52, 0.80, 0.16),
        (0.92, 0.70, 0.03),
        (0.94, 0.27, 0.27),
    )

    index = min(int(u * 4), 3)
    fraction = u * 4 - index

    rgb = tuple(
        a + fraction * (b - a)
        for a, b in zip(
            stops[index],
            stops[index + 1],
        )
    )

    color = ColorRGBA()
    color.r, color.g, color.b = rgb
    color.a = 1.0

    return color


def display_point(position):
    """Reflect CARLA world Y without modifying source geometry."""

    values = (
        position.x,
        position.y,
        position.z,
    )

    if not all(math.isfinite(v) for v in values):
        raise ValueError("Nonfinite trajectory position")

    point = Point()
    point.x = float(position.x)
    point.y = -float(position.y)
    point.z = float(position.z) + Z_OFFSET_M

    return point


def make_marker(header, marker_id, marker_type):
    marker = Marker()

    marker.header = copy.deepcopy(header)
    marker.header.frame_id = DISPLAY_FRAME

    marker.ns = NAMESPACE
    marker.id = marker_id
    marker.type = marker_type
    marker.action = Marker.ADD

    marker.pose.orientation.w = 1.0

    marker.color.r = 1.0
    marker.color.g = 1.0
    marker.color.b = 1.0
    marker.color.a = 1.0

    (
        marker.lifetime.sec,
        marker.lifetime.nanosec,
    ) = divmod(LIFETIME_NS, 1_000_000_000)

    return marker


def clear_trajectory_markers(header):
    """Delete only markers owned by this visualizer."""

    result = MarkerArray()

    for marker_id in MARKER_IDS:
        marker = make_marker(
            header,
            marker_id,
            Marker.LINE_STRIP,
        )

        marker.action = Marker.DELETE
        result.markers.append(marker)

    return result


def duration_ns(duration):
    return (
        duration.sec * 1_000_000_000
        + duration.nanosec
    )


def build_trajectory_markers(trajectory):
    """Build markers or clear previous geometry on invalid input."""

    header = trajectory.header

    if (
        not trajectory.valid
        or header.frame_id != SOURCE_FRAME
        or len(trajectory.points) < 2
    ):
        return clear_trajectory_markers(header)

    positions = []
    colors = []
    velocities = []
    times = []

    try:
        for state in trajectory.points:
            speed = float(
                state.longitudinal_velocity_mps
            )

            if not math.isfinite(speed) or speed < 0.0:
                raise ValueError("Invalid velocity")

            positions.append(
                display_point(state.pose.position)
            )

            colors.append(speed_color(speed))
            velocities.append(speed)

            times.append(
                duration_ns(state.time_from_start)
            )

    except ValueError:
        return clear_trajectory_markers(header)

    if times[0] != 0 or any(
        b <= a for a, b in zip(times, times[1:])
    ):
        return clear_trajectory_markers(header)

    result = MarkerArray()

    line = make_marker(
        header, LINE_ID, Marker.LINE_STRIP
    )

    line.scale.x = 0.14
    line.points = positions
    line.colors = colors

    result.markers.append(line)

    samples = make_marker(
        header, SAMPLES_ID, Marker.SPHERE_LIST
    )

    samples.scale.x = 0.10
    samples.scale.y = 0.10
    samples.scale.z = 0.10

    samples.points = positions
    samples.colors = colors

    result.markers.append(samples)

    for marker_id, position, rgb in (
        (START_ID, positions[0], (0.2, 0.6, 1.0)),
        (END_ID, positions[-1], (1.0, 1.0, 1.0)),
    ):
        marker = make_marker(
            header, marker_id, Marker.SPHERE
        )

        marker.pose.position = copy.deepcopy(position)

        marker.scale.x = 0.30
        marker.scale.y = 0.30
        marker.scale.z = 0.30

        (
            marker.color.r,
            marker.color.g,
            marker.color.b,
        ) = rgb

        result.markers.append(marker)

    text = make_marker(
        header,
        TEXT_ID,
        Marker.TEXT_VIEW_FACING,
    )

    text.pose.position = copy.deepcopy(positions[0])
    text.pose.position.z += 0.8
    text.scale.z = 0.30

    text.text = (
        "Local trajectory (route-only)\n"
        f"Route: {trajectory.route_id} | "
        f"Trajectory: {trajectory.trajectory_id}\n"
        f"Points: {len(positions)} | "
        f"Duration: {times[-1] / 1e9:.2f} s\n"
        f"Peak speed: {max(velocities):.2f} m/s"
    )

    result.markers.append(text)

    return result
