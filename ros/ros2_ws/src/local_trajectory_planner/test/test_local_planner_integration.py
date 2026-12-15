"""Black-box ROS2 integration tests for the route-only local planner."""

import math
import time
import uuid

import pytest
import rclpy

from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    QoSDurabilityPolicy,
    QoSReliabilityPolicy,
)

from autonomy_interfaces.msg import RoutePlan, Trajectory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from local_trajectory_planner.local_trajectory_planner_node import (
    LocalTrajectoryPlannerNode,
)


class Harness:

    def __init__(self):
        prefix = "/local_planner_test_" + uuid.uuid4().hex

        topics = {
            k: prefix + "/" + k
            for k in ("route", "odom", "trajectory", "status")
        }

        args = ["--ros-args"]

        for k, v in topics.items():
            args += ["-p", f"{k}_topic:={v}"]

        rclpy.init(args=args)

        self.executor = SingleThreadedExecutor()

        self.node = Node(
            "planner_test_fixture",
            use_global_arguments=False,
        )

        self.executor.add_node(self.node)

        self.planner = None
        self.ego = None
        self.trajectories = {}
        self.statuses = {}

        qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )

        self.route_pub = self.node.create_publisher(
            RoutePlan, topics["route"], qos
        )

        self.odom_pub = self.node.create_publisher(
            Odometry, topics["odom"], 10
        )

        self.trajectory_sub = self.node.create_subscription(
            Trajectory,
            topics["trajectory"],
            self.on_trajectory,
            10,
        )

        self.status_sub = self.node.create_subscription(
            String,
            topics["status"],
            self.on_status,
            10,
        )

        self.timer = self.node.create_timer(
            0.05, self.publish_odom
        )

    def start(self):
        self.planner = LocalTrajectoryPlannerNode()
        self.executor.add_node(self.planner)

    def close(self):
        for node in (self.planner, self.node):
            if node is not None:
                self.executor.remove_node(node)
                node.destroy_node()

        self.executor.shutdown()

        if rclpy.ok():
            rclpy.shutdown()

    def on_trajectory(self, msg):
        self.trajectories[msg.trajectory_id] = msg

    def on_status(self, msg):
        fields = dict(
            t.split("=", 1)
            for t in msg.data.split()
            if "=" in t
        )

        self.statuses[int(fields["trajectory_id"])] = fields

    def set_ego(
        self,
        x=0.,
        y=0.,
        yaw=0.,
        speed=0.,
        frame="carla_world",
    ):
        self.ego = (x, y, yaw, speed, frame)

    def publish_odom(self):
        if self.ego is None:
            return

        x, y, yaw, speed, frame = self.ego

        msg = Odometry()

        msg.header.stamp = (
            self.node.get_clock().now().to_msg()
        )

        msg.header.frame_id = frame
        msg.child_frame_id = "hero"

        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)

        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)

        # Reproduce the CARLA bridge's world-frame twist.
        msg.twist.twist.linear.x = speed * math.cos(yaw)
        msg.twist.twist.linear.y = speed * math.sin(yaw)

        self.odom_pub.publish(msg)

    def route(
        self,
        route_id=1,
        revision=1,
        yaw=0.,
        valid=True,
        length=50.,
    ):
        msg = RoutePlan()

        msg.header.stamp = (
            self.node.get_clock().now().to_msg()
        )

        msg.header.frame_id = "carla_world"
        msg.mission_id = 1
        msg.route_id = route_id
        msg.map_revision = revision

        msg.status = (
            RoutePlan.STATUS_VALID
            if valid
            else RoutePlan.STATUS_INVALID
        )

        msg.confidence = 1. if valid else 0.

        msg.coarse_reference_path.header = msg.header

        for i in range(round(length / .5) + 1):
            p = PoseStamped()
            p.header = msg.header

            p.pose.position.x = i * .5 * math.cos(yaw)
            p.pose.position.y = i * .5 * math.sin(yaw)

            p.pose.orientation.z = math.sin(yaw / 2)
            p.pose.orientation.w = math.cos(yaw / 2)

            msg.coarse_reference_path.poses.append(p)

        msg.start = msg.coarse_reference_path.poses[0]
        msg.goal = msg.coarse_reference_path.poses[-1]

        if not valid:
            msg.coarse_reference_path.poses = []

        self.route_pub.publish(msg)

    def wait(
        self,
        route_id=1,
        reason="OK",
        after=0,
        predicate=None,
    ):
        deadline = time.monotonic() + 8.

        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=.05)

            common_ids = (
                self.trajectories.keys()
                & self.statuses.keys()
            )

            for i in sorted(common_ids, reverse=True):
                t = self.trajectories[i]
                s = self.statuses[i]

                if (
                    i <= after
                    or t.route_id != route_id
                    or s["reason"] != reason
                ):
                    continue

                if predicate is not None and not predicate(t):
                    continue

                assert t.trajectory_id == int(s["trajectory_id"])
                assert t.route_id == int(s["route_id"])
                assert t.map_revision == int(s["map_revision"])
                assert len(t.points) == int(s["points"])
                assert str(t.valid) == s["valid"]
                assert s["mode"] == "ROUTE_ONLY_OPEN_LOOP"
                assert t.header.frame_id == "carla_world"
                assert t.confidence == 0.
                assert t.valid == (reason == "OK")

                if not t.valid:
                    assert not t.points
                    assert float(s["length_m"]) == 0.
                    assert float(s["duration_s"]) == 0.

                return t, s

        pytest.fail(
            f"Timeout: route={route_id}, "
            f"reason={reason}, after={after}; "
            f"recent statuses={list(self.statuses.values())[-3:]}"
        )


@pytest.fixture
def h():
    harness = Harness()

    try:
        yield harness
    finally:
        harness.close()


def check(t, start, end, initial, terminal, count):
    assert t.valid
    assert len(t.points) == count

    p = t.points

    for point, xy in ((p[0], start), (p[-1], end)):
        assert (
            point.pose.position.x,
            point.pose.position.y,
        ) == pytest.approx(xy, abs=1e-6)

    assert p[0].longitudinal_velocity_mps == (
        pytest.approx(initial, abs=1e-6)
    )

    assert p[-1].longitudinal_velocity_mps == (
        pytest.approx(terminal, abs=1e-6)
    )

    times = [
        q.time_from_start.sec * 10**9
        + q.time_from_start.nanosec
        for q in p
    ]

    assert times[0] == 0

    assert all(
        b > a for a, b in zip(times, times[1:])
    )

    for q in p:
        assert 0 <= q.longitudinal_velocity_mps <= 5.000001

        assert (
            -2.000001
            <= q.longitudinal_acceleration_mps2
            <= 1.500001
        )

        assert abs(q.steering_angle_rad) <= (
            math.radians(30) + 1e-6
        )

        assert (
            q.longitudinal_velocity_mps**2
            * abs(q.curvature)
            <= 2.00001
        )


@pytest.mark.parametrize(
    "ego,yaw,end,terminal,count,stop",
    [
        (
            (0., 0., 0., 0.),
            0., (20., 0.), 5., 41, False,
        ),
        (
            (5., 0., 0., 3.),
            0., (25., 0.), 5., 41, False,
        ),
        (
            (0., .4, 0., 0.),
            0., (20., 0.), 5., 41, False,
        ),
        (
            (35., 0., 0., 3.),
            0., (50., 0.), 0., 31, True,
        ),
        (
            (0., 0., math.pi / 2, 3.),
            math.pi / 2, (0., 20.), 5., 41, False,
        ),
    ],
    ids=[
        "straight",
        "moving",
        "offset",
        "terminal",
        "rotated",
    ],
)
def test_nominal(h, ego, yaw, end, terminal, count, stop):
    h.start()
    h.set_ego(*ego)
    h.route(yaw=yaw)

    t, s = h.wait()

    check(t, ego[:2], end, ego[3], terminal, count)

    assert s["stop_at_end"] == str(stop)

    assert float(s["initial_velocity_mps"]) == (
        pytest.approx(ego[3])
    )

    curvature = max(
        abs(p.curvature) for p in t.points
    )

    if ego[1] == .4:
        assert float(s["ego_d_m"]) == pytest.approx(.4)
        assert curvature > 0
    else:
        assert curvature < 1e-6


@pytest.mark.parametrize(
    "ego,valid,frame,reason",
    [
        (
            (0., 0., 0., 8.),
            True,
            "carla_world",
            "INITIAL_SPEED_LIMIT_EXCEEDED",
        ),
        (
            (5., 0., 0., -2.),
            True,
            "carla_world",
            "REVERSE_MOTION_UNSUPPORTED",
        ),
        (
            (0., 5., 0., 0.),
            True,
            "carla_world",
            "EGO_TOO_FAR_FROM_ROUTE",
        ),
        (
            (0., 0., 0., 0.),
            False,
            "carla_world",
            "INVALID_ROUTE_STATUS",
        ),
        (
            (0., 0., 0., 0.),
            True,
            "wrong_world",
            "FRAME_MISMATCH",
        ),
    ],
    ids=[
        "overspeed",
        "reverse",
        "far",
        "invalid_route",
        "wrong_frame",
    ],
)
def test_rejection(h, ego, valid, frame, reason):
    h.start()
    h.set_ego(*ego, frame=frame)
    h.route(valid=valid)

    h.wait(reason=reason)


def test_waiting_for_route(h):
    h.start()
    h.set_ego()

    h.wait(
        route_id=0,
        reason="WAITING_FOR_ROUTE",
    )


def test_waiting_for_odometry(h):
    h.start()
    h.route()

    h.wait(reason="WAITING_FOR_ODOMETRY")


def test_stale_and_recovery(h):
    h.start()
    h.set_ego(speed=3.)
    h.route()

    initial, _ = h.wait()

    h.ego = None

    stale, s = h.wait(
        reason="STALE_ODOMETRY",
        after=initial.trajectory_id,
    )

    assert float(s["odom_age_s"]) >= .5

    h.set_ego(x=2., speed=3.)

    recovered, _ = h.wait(
        after=stale.trajectory_id,
        predicate=lambda t: (
            t.valid
            and abs(t.points[0].pose.position.x - 2.) < 1e-6
        ),
    )

    check(
        recovered,
        (2., 0.),
        (22., 0.),
        3.,
        5.,
        41,
    )


def test_advancing_horizon(h):
    h.start()
    h.route()

    previous = 0

    for x in (0., 5., 10.):
        h.set_ego(x=x, speed=3.)

        t, s = h.wait(
            after=previous,
            predicate=lambda t: (
                t.valid
                and abs(t.points[0].pose.position.x - x) < 1e-6
            ),
        )

        check(
            t,
            (x, 0.),
            (x + 20., 0.),
            3.,
            5.,
            41,
        )

        assert float(s["ego_s_m"]) == pytest.approx(x)

        previous = t.trajectory_id


def test_route_replacement(h):
    h.start()
    h.set_ego()

    h.route(route_id=10)

    initial, _ = h.wait(route_id=10)

    assert initial.map_revision == 1

    h.route(
        route_id=11,
        revision=2,
        length=15.,
    )

    replacement, _ = h.wait(
        route_id=11,
        after=initial.trajectory_id,
    )

    assert replacement.map_revision == 2

    check(
        replacement,
        (0., 0.),
        (15., 0.),
        0.,
        0.,
        31,
    )

    h.route(
        route_id=12,
        revision=2,
        valid=False,
    )

    invalid, _ = h.wait(
        route_id=12,
        reason="INVALID_ROUTE_STATUS",
        after=replacement.trajectory_id,
    )

    assert invalid.map_revision == 2


def test_late_route_subscription(h):
    h.route(
        route_id=20,
        revision=3,
    )

    h.set_ego(speed=3.)

    h.start()

    t, _ = h.wait(route_id=20)

    assert t.map_revision == 3

    check(
        t,
        (0., 0.),
        (20., 0.),
        3.,
        5.,
        41,
    )
