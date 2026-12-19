"""ROS2 diagnostic visualization of selected local trajectories."""

import time

import rclpy

from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    HistoryPolicy,
    ReliabilityPolicy,
    DurabilityPolicy,
)

from autonomy_interfaces.msg import Trajectory
from std_msgs.msg import Header
from visualization_msgs.msg import MarkerArray

from planning_visualization.trajectory_marker_geometry import (
    DISPLAY_FRAME,
    build_trajectory_markers,
    clear_trajectory_markers,
)


class TrajectoryVisualizerNode(Node):

    def __init__(self):
        super().__init__("trajectory_visualizer")

        self.declare_parameter(
            "trajectory_topic",
            "/planning/trajectory",
        )

        self.declare_parameter(
            "marker_topic",
            "/planning/trajectory/markers_viz",
        )

        self._last_arrival = None
        self._visible = False
        self._stale_timeout_s = 1.0

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self._pub = self.create_publisher(
            MarkerArray,
            self.get_parameter("marker_topic").value,
            qos,
        )

        self._subscription = self.create_subscription(
            Trajectory,
            self.get_parameter("trajectory_topic").value,
            self._on_trajectory,
            qos,
        )

        self._timer = self.create_timer(
            0.1,
            self._check_timeout,
        )

        self.get_logger().info(
            "Trajectory visualizer ready: "
            "/planning/trajectory -> "
            "/planning/trajectory/markers_viz "
            f"({DISPLAY_FRAME})"
        )

    def _on_trajectory(self, message):
        self._last_arrival = time.monotonic()

        markers = build_trajectory_markers(message)

        self._pub.publish(markers)

        self._visible = any(
            marker.action == marker.ADD
            for marker in markers.markers
        )

    def _check_timeout(self):
        if not self._visible:
            return

        if self._last_arrival is None:
            return

        age = time.monotonic() - self._last_arrival

        if age <= self._stale_timeout_s:
            return

        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = DISPLAY_FRAME

        self._pub.publish(
            clear_trajectory_markers(header)
        )

        self._visible = False

        self.get_logger().warn(
            "Trajectory input timed out; markers cleared."
        )


def main(args=None):
    rclpy.init(args=args)

    node = TrajectoryVisualizerNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
