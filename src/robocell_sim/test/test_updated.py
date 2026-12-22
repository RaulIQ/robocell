"""Wheel odometry from the live joint subscription."""

from __future__ import annotations

import math
import secrets
from queue import SimpleQueue
from typing import TYPE_CHECKING

import pytest
from hamcrest import assert_that, equal_to
from rclpy.context import Context
from rclpy.node import Node
from robocell_sim.robot.implementations.drive.differential import Differential
from robocell_sim.robot.implementations.odometry.parked import Parked
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.implementations.motor.reported import Reported
from robocell_sim.ros.implementations.odometry.updated import Updated
from robocell_sim.ros.implementations.wiring.geared import Geared

from test.kept import Kept

if TYPE_CHECKING:
    from robocell_sim.ros.messages import Header, Odometry


def subscribed(
    wheels: tuple[str, str], messages: list[Odometry]
) -> tuple[Kept, Updated]:
    """Wire the joint report to the odometry queue and its output topic."""
    context = Context()
    context.init()
    node = Node(f"odometry{secrets.token_hex(4)}", context=context)
    inbox: SimpleQueue[tuple[int, int, float, Header]] = SimpleQueue()
    Geared(node, wheels, 3584, "map").count(inbox)
    return Kept(next(iter(node.subscriptions)).callback), Updated(
        inbox,
        Latest((Parked(Differential(0.04, 0.3), 3584, (0.0, 0.0, 0.0)),)),
        "base",
        (Kept(messages.append), (1e-4, 4e-4)),
    )


@pytest.mark.parametrize("queued", [False, True])
def test_velocity_uses_the_last_accepted_capture(*, queued: bool) -> None:
    """Neither duplicate nor backward stamps may change the next estimate."""
    wheels = ("port", "starboard")
    messages: list[Odometry] = []
    topic, updates = subscribed(wheels, messages)
    for stamp, angles in (
        (10_000, (math.pi / 2, -math.pi)),
        (10_000, (math.pi, math.pi)),
        (9_980, (0.0, -math.pi / 4)),
        (10_020, (math.pi, -math.pi / 2)),
    ):
        Reported((stamp * 10**6, angles, (0.0, 0.0)), wheels, topic).publish()
        if not queued:
            updates.publish()
    updates.publish()
    assert_that(
        [
            (
                message.header.stamp.sec,
                message.header.stamp.nanosec,
                round(message.pose.pose.position.x, 9),
                round(message.twist.twist.linear.x, 9),
            )
            for message in messages
        ],
        equal_to(
            [
                (10, 0, 0.0, 0.0),
                (10, 20_000_000, round(0.02 * math.pi, 9), round(math.pi, 9)),
            ]
        ),
        "odometry did not retain the last accepted counts and interval",
    )
