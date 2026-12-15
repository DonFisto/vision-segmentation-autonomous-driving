"""Tests for local planner ego-state conversion."""

import math

import pytest

from geometry_msgs.msg import Quaternion

from local_trajectory_planner.local_trajectory_planner_node import (
    quaternion_to_yaw,
    longitudinal_velocity,
)


@pytest.mark.parametrize(
    "yaw",
    [0.0, math.pi / 2, -math.pi / 2, math.pi],
)
def test_quaternion_yaw(yaw):
    q = Quaternion(
        z=math.sin(yaw / 2),
        w=math.cos(yaw / 2),
    )

    assert quaternion_to_yaw(q) == pytest.approx(yaw)


def test_quaternion_normalization():
    q = Quaternion(z=2.0, w=2.0)

    assert quaternion_to_yaw(q) == pytest.approx(
        math.pi / 2
    )


def test_degenerate_quaternion():
    with pytest.raises(ValueError):
        quaternion_to_yaw(
            Quaternion(x=0.0, y=0.0, z=0.0, w=0.0)
        )


@pytest.mark.parametrize(
    "yaw",
    [0.0, math.pi / 4, math.pi / 2, -math.pi / 2],
)
def test_forward_velocity(yaw):
    speed = 4.0

    result = longitudinal_velocity(
        speed * math.cos(yaw),
        speed * math.sin(yaw),
        yaw,
    )

    assert result == pytest.approx(speed)


def test_reverse_velocity():
    assert longitudinal_velocity(
        -3.0, 0.0, 0.0
    ) == pytest.approx(-3.0)


def test_lateral_velocity():
    assert longitudinal_velocity(
        0.0, 3.0, 0.0
    ) == pytest.approx(0.0)


def test_stationary_vehicle():
    assert longitudinal_velocity(
        0.0, 0.0, math.pi / 4
    ) == 0.0


def test_nonfinite_velocity():
    with pytest.raises(ValueError):
        longitudinal_velocity(math.nan, 0.0, 0.0)
