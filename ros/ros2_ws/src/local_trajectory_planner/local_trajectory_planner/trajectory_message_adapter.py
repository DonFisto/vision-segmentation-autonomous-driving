"""Convert numerical local trajectories into ROS2 messages."""

import math

from autonomy_interfaces.msg import (
    Trajectory,
    TrajectoryPoint,
)

from .trajectory_builder import LocalTrajectory


def duration_to_nanoseconds(seconds: float) -> int:
    """Convert a nonnegative duration to integer nanoseconds."""

    if not math.isfinite(seconds) or seconds < 0.0:
        raise ValueError("Invalid trajectory duration")

    nanoseconds = round(seconds * 1_000_000_000)

    if nanoseconds // 1_000_000_000 > 2_147_483_647:
        raise ValueError("Trajectory duration overflow")

    return nanoseconds


def build_trajectory_message(
    trajectory: LocalTrajectory,
    trajectory_id: int,
    route_id: int,
    map_revision: int,
    stamp,
    frame_id: str = "carla_world",
) -> Trajectory:
    """Serialize a planar trajectory without changing its geometry."""

    if not frame_id:
        raise ValueError("Missing trajectory frame")

    message = Trajectory()

    message.header.stamp = stamp
    message.header.frame_id = frame_id

    message.trajectory_id = trajectory_id
    message.route_id = route_id
    message.map_revision = map_revision

    # Confidence is not calibrated in route-only planning.
    message.confidence = 0.0
    message.valid = False

    if not trajectory.valid:
        return message

    if len(trajectory.points) < 2:
        raise ValueError("Insufficient trajectory points")

    previous_ns = -1
    points = []

    for index, state in enumerate(trajectory.points):
        values = (
            state.x,
            state.y,
            state.heading_rad,
            state.longitudinal_velocity_mps,
            state.longitudinal_acceleration_mps2,
            state.curvature,
            state.steering_angle_rad,
        )

        if not all(math.isfinite(v) for v in values):
            raise ValueError("Nonfinite trajectory state")

        if state.longitudinal_velocity_mps < 0.0:
            raise ValueError("Negative longitudinal velocity")

        time_ns = duration_to_nanoseconds(
            state.time_from_start_s
        )

        if index == 0 and time_ns != 0:
            raise ValueError("Nonzero initial trajectory time")

        if time_ns <= previous_ns:
            raise ValueError("Non-increasing trajectory time")

        previous_ns = time_ns

        point = TrajectoryPoint()

        sec, nanosec = divmod(
            time_ns,
            1_000_000_000,
        )

        point.time_from_start.sec = sec
        point.time_from_start.nanosec = nanosec

        point.pose.position.x = state.x
        point.pose.position.y = state.y

        # The numerical planner currently operates in 2D.
        point.pose.position.z = 0.0

        point.pose.orientation.x = 0.0
        point.pose.orientation.y = 0.0

        point.pose.orientation.z = math.sin(
            state.heading_rad / 2.0
        )

        point.pose.orientation.w = math.cos(
            state.heading_rad / 2.0
        )

        point.longitudinal_velocity_mps = (
            state.longitudinal_velocity_mps
        )

        point.longitudinal_acceleration_mps2 = (
            state.longitudinal_acceleration_mps2
        )

        point.curvature = state.curvature
        point.steering_angle_rad = state.steering_angle_rad

        points.append(point)

    message.points = points
    message.valid = True

    return message
