"""Periodic route-based local trajectory planning."""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    QoSHistoryPolicy,
    QoSReliabilityPolicy,
    QoSDurabilityPolicy,
    qos_profile_sensor_data,
)

from autonomy_interfaces.msg import RoutePlan, Trajectory
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from .reference_path import build_local_reference
from .lateral_lattice import (
    build_lateral_lattice,
    search_lateral_lattice,
)
from .trajectory_builder import (
    LocalTrajectory,
    build_trajectory,
)
from .trajectory_message_adapter import (
    build_trajectory_message,
)


def quaternion_to_yaw(q):
    """Extract planar yaw from a finite, nonzero quaternion."""

    values = (q.x, q.y, q.z, q.w)

    if not all(math.isfinite(v) for v in values):
        raise ValueError("Nonfinite quaternion")

    norm = math.hypot(*values)

    if norm < 1e-8:
        raise ValueError("Degenerate quaternion")

    x, y, z, w = (v / norm for v in values)

    return math.atan2(
        2.0 * (w * z + x * y),
        1.0 - 2.0 * (y * y + z * z),
    )


def longitudinal_velocity(vx, vy, yaw):
    """Project CARLA world-frame velocity onto ego heading."""

    if not all(math.isfinite(v) for v in (vx, vy, yaw)):
        raise ValueError("Nonfinite velocity")

    return vx * math.cos(yaw) + vy * math.sin(yaw)


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class LocalTrajectoryPlannerNode(Node):

    def __init__(self):
        super().__init__("local_trajectory_planner")

        self.declare_parameter(
            "route_topic", "/planning/route_plan"
        )
        self.declare_parameter(
            "odom_topic", "/carla/hero_odom"
        )
        self.declare_parameter(
            "trajectory_topic", "/planning/trajectory"
        )
        self.declare_parameter(
            "status_topic", "/planning/local/status"
        )
        self.declare_parameter("frame_id", "carla_world")
        self.declare_parameter("planning_rate_hz", 5.0)
        self.declare_parameter("max_odom_age_s", 0.5)
        self.declare_parameter(
            "max_initial_position_error_m", 0.25
        )
        self.declare_parameter(
            "max_initial_heading_error_deg", 15.0
        )

        self._frame_id = self.get_parameter("frame_id").value
        self._rate = self.get_parameter(
            "planning_rate_hz"
        ).value

        self._max_odom_age = self.get_parameter(
            "max_odom_age_s"
        ).value

        self._max_position_error = self.get_parameter(
            "max_initial_position_error_m"
        ).value

        self._max_heading_error = math.radians(
            self.get_parameter(
                "max_initial_heading_error_deg"
            ).value
        )

        limits = (
            self._rate,
            self._max_odom_age,
            self._max_position_error,
            self._max_heading_error,
        )

        if not all(
            math.isfinite(v) and v > 0.0 for v in limits
        ):
            raise ValueError("Invalid planner parameters")

        self._route = None
        self._odom = None
        self._odom_arrival = None
        self._trajectory_id = 0
        self._last_reason = None
        self._last_clock_ns = None

        route_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._route_subscription = self.create_subscription(
            RoutePlan,
            self.get_parameter("route_topic").value,
            self._route_callback,
            route_qos,
        )

        self._odom_subscription = self.create_subscription(
            Odometry,
            self.get_parameter("odom_topic").value,
            self._odom_callback,
            qos_profile_sensor_data,
        )

        self._trajectory_publisher = self.create_publisher(
            Trajectory,
            self.get_parameter("trajectory_topic").value,
            1,
        )

        self._status_publisher = self.create_publisher(
            String,
            self.get_parameter("status_topic").value,
            10,
        )

        self._timer = self.create_timer(
            1.0 / self._rate,
            self._planning_tick,
        )

        self.get_logger().info(
            "Local planner started: "
            f"rate={self._rate:.1f} Hz "
            f"frame={self._frame_id} "
            "mode=ROUTE_ONLY_OPEN_LOOP"
        )

    def _route_callback(self, message):
        # Replace even when invalid: never retain an old
        # valid route after receiving an invalid route.
        self._route = message

    def _odom_callback(self, message):
        self._odom = message
        self._odom_arrival = time.monotonic()

    def _publish_result(
        self,
        trajectory,
        stamp,
        detail="",
    ):
        self._trajectory_id += 1

        route_id = 0
        map_revision = 0

        if self._route is not None:
            route_id = self._route.route_id
            map_revision = self._route.map_revision

        message = build_trajectory_message(
            trajectory=trajectory,
            trajectory_id=self._trajectory_id,
            route_id=route_id,
            map_revision=map_revision,
            stamp=stamp,
            frame_id=self._frame_id,
        )

        self._trajectory_publisher.publish(message)

        status = String()
        status.data = (
            "mode=ROUTE_ONLY_OPEN_LOOP "
            f"valid={message.valid} "
            f"reason={trajectory.reason} "
            f"route_id={route_id} "
            f"map_revision={map_revision} "
            f"trajectory_id={self._trajectory_id} "
            f"points={len(message.points)} "
            f"length_m={trajectory.length_m:.3f} "
            f"duration_s={trajectory.duration_s:.3f} "
            f"{detail}"
        )

        self._status_publisher.publish(status)

        if trajectory.reason != self._last_reason:
            self.get_logger().info(status.data)
            self._last_reason = trajectory.reason

    def _reject(self, reason, stamp, detail=""):
        self._publish_result(
            LocalTrajectory(False, reason),
            stamp,
            detail,
        )

    def _planning_tick(self):
        started = time.monotonic()
        now = self.get_clock().now()
        stamp = now.to_msg()

        if (
            self._last_clock_ns is not None
            and now.nanoseconds < self._last_clock_ns
        ):
            self._last_clock_ns = now.nanoseconds
            self._odom = None
            self._odom_arrival = None
            self._route = None

            self._reject("CLOCK_RESET", stamp)
            return

        self._last_clock_ns = now.nanoseconds

        try:
            self._plan(stamp, now.nanoseconds, started)

        except (ValueError, OverflowError) as exc:
            self._reject(
                "PLANNING_INPUT_ERROR",
                stamp,
                f"error={exc}",
            )

    def _plan(self, stamp, now_ns, started):
        route = self._route
        odom = self._odom

        if route is None:
            self._reject("WAITING_FOR_ROUTE", stamp)
            return

        if route.status != RoutePlan.STATUS_VALID:
            self._reject("INVALID_ROUTE_STATUS", stamp)
            return

        if odom is None:
            self._reject("WAITING_FOR_ODOMETRY", stamp)
            return

        path_msg = route.coarse_reference_path

        if (
            route.header.frame_id != self._frame_id
            or path_msg.header.frame_id != self._frame_id
            or odom.header.frame_id != self._frame_id
            or odom.child_frame_id != "hero"
        ):
            self._reject("FRAME_MISMATCH", stamp)
            return

        age_s = (
            now_ns - stamp_ns(odom.header.stamp)
        ) / 1e9

        arrival_age_s = (
            time.monotonic() - self._odom_arrival
        )

        if (
            stamp_ns(odom.header.stamp) <= 0
            or age_s < 0.0
            or age_s > self._max_odom_age
            or arrival_age_s > self._max_odom_age
        ):
            self._reject(
                "STALE_ODOMETRY",
                stamp,
                f"odom_age_s={age_s:.3f}",
            )
            return

        route_points = []

        for pose in path_msg.poses:
            if (
                pose.header.frame_id
                and pose.header.frame_id != self._frame_id
            ):
                self._reject("FRAME_MISMATCH", stamp)
                return

            route_points.append((
                float(pose.pose.position.x),
                float(pose.pose.position.y),
            ))

        position = odom.pose.pose.position
        yaw = quaternion_to_yaw(
            odom.pose.pose.orientation
        )

        velocity = odom.twist.twist.linear

        initial_velocity = longitudinal_velocity(
            velocity.x,
            velocity.y,
            yaw,
        )

        if initial_velocity < -0.05:
            self._reject(
                "REVERSE_MOTION_UNSUPPORTED",
                stamp,
            )
            return

        # Permit a small negative measurement tolerance.
        initial_velocity = max(0.0, initial_velocity)

        reference = build_local_reference(
            route_points,
            float(position.x),
            float(position.y),
            yaw,
        )

        if not reference.valid:
            self._reject(reference.reason, stamp)
            return

        lattice = build_lateral_lattice(reference)
        path = search_lateral_lattice(lattice)

        if not path.valid:
            self._reject(path.reason, stamp)
            return

        first = path.samples[0]

        position_error = math.hypot(
            first.x - position.x,
            first.y - position.y,
        )

        heading_error = abs(math.atan2(
            math.sin(first.heading_rad - yaw),
            math.cos(first.heading_rad - yaw),
        ))

        if (
            position_error > self._max_position_error
            or heading_error > self._max_heading_error
        ):
            self._reject(
                "INITIAL_STATE_MISMATCH",
                stamp,
                f"position_error_m={position_error:.3f} "
                f"heading_error_deg="
                f"{math.degrees(heading_error):.2f}",
            )
            return

        # Use the actual end of the global reference,
        # not the end of every rolling planning horizon.
        route_length = sum(
            math.hypot(
                b[0] - a[0],
                b[1] - a[1],
            )
            for a, b in zip(
                route_points, route_points[1:]
            )
        )

        stop_at_end = (
            route_length - reference.end_s_m <= 1e-6
        )

        trajectory = build_trajectory(
            path,
            initial_velocity_mps=initial_velocity,
            stop_at_end=stop_at_end,
        )

        elapsed_ms = (
            time.monotonic() - started
        ) * 1000.0

        self._publish_result(
            trajectory,
            stamp,
            detail=(
                f"ego_s_m={reference.start_s_m:.3f} "
                f"ego_d_m={reference.ego_d_m:.3f} "
                f"initial_velocity_mps={initial_velocity:.3f} "
                f"nodes={len(lattice.graph.nodes)} "
                f"edges={len(lattice.graph.edges)} "
                f"rejected_edges={len(lattice.rejected_edges)} "
                f"stop_at_end={stop_at_end} "
                f"odom_age_s={age_s:.3f} "
                f"planning_ms={elapsed_ms:.3f}"
            ),
        )


def main(args=None):
    rclpy.init(args=args)
    node = LocalTrajectoryPlannerNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
