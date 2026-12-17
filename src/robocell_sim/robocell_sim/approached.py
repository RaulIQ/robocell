#!/usr/bin/env python3
"""Convert observed target positions into Nav2 follow goals."""

import math
from collections import deque
from collections.abc import Callable
from contextlib import ExitStack, suppress
from dataclasses import dataclass
from functools import partial
from typing import TYPE_CHECKING, final, override

import rclpy
from nav_msgs.msg import OccupancyGrid  # type: ignore[import-untyped]
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rclpy.utilities import try_shutdown
from std_msgs.msg import String

from robocell_sim.robot.implementations.detection.recent import (
    GOAL_LIMIT,
    OBSERVATION,
    Recent,
)
from robocell_sim.robot.implementations.following.search import Search
from robocell_sim.robot.implementations.following.search_session import Session
from robocell_sim.robot.interfaces.searching import Point
from robocell_sim.robot.interfaces.seeking import Seeking
from robocell_sim.robot.interfaces.viewing import Viewing
from robocell_sim.ros.implementations.clock.timed import Timed
from robocell_sim.ros.implementations.pose.frontier import Frontiers
from robocell_sim.ros.implementations.pose.goal import Goal
from robocell_sim.ros.implementations.pose.offered import Offered
from robocell_sim.ros.implementations.pose.reports import Reports
from robocell_sim.ros.implementations.pose.unreachable import UnreachableError
from robocell_sim.ros.implementations.pose.viewpoint import Viewpoint
from robocell_sim.ros.interfaces.reporting import Reporting
from robocell_sim.ros.interfaces.tracking import Tracking
from robocell_sim.ros.messages import (
    Buffer,
    GoalInfo,
    PoseStamped,
    TransformException,
    TransformListener,
)

if TYPE_CHECKING:
    from rclpy.impl.rcutils_logger import RcutilsLogger


@final
@dataclass(frozen=True)
class Track(Tracking):
    """Deliver ROS events to the session on the node's single event loop."""

    _active: list[Seeking]
    _camera: tuple[deque[PoseStamped], Callable[[int], bool]]
    _mapping: tuple[deque[OccupancyGrid], Viewing]
    _reports: Reporting

    @override
    def __call__(self, distance: float, target: Point, robot: Point) -> Point:
        point, mode = self._active[0].approach(distance, target, robot)
        self._reports.select(mode)
        return point

    @override
    def enable(self, message: GoalInfo) -> None:
        session = self._active[0].enable(
            bytes(message.goal_id.uuid),
            Time.from_msg(message.stamp).nanoseconds,
        )
        if session is not self._active[0]:
            self._reports.select("direct")
            self._active[0] = session

    @override
    def remember(self, message: PoseStamped) -> None:
        observations, eligible = self._camera
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        if message.header.frame_id == "odom" and eligible(stamp):
            point = message.pose.position
            session = self._active[0].remember(stamp, (point.x, point.y))
            if session is not self._active[0]:
                observations.append(message)
                self._active[0] = session

    @override
    def reject(self, message: PoseStamped) -> None:
        point = message.pose.position
        self._active[0] = self._active[0].reject(
            Time.from_msg(message.header.stamp).nanoseconds, (point.x, point.y)
        )

    @override
    def seek(self, distance: float, node: Node) -> None:
        now = node.get_clock().now()
        maps, locate = self._mapping
        try:
            self._active[0], event = self._active[0].advance(
                now.nanoseconds, distance, locate, mapped=bool(maps)
            )
        except (TransformException, UnreachableError) as error:
            node.get_logger().info(str(error), throttle_duration_sec=2.0)
            return
        if event[0] == "expire":
            self._reports.expire(event[1], event[2])
        elif event[0] == "viewpoint":
            self._reports.publish(now, event[1])


def reports(node: Node, profile: QoSProfile) -> Reports:
    """Connect the Follow and Search publishers."""
    return Reports(
        ["direct"],
        (
            node.create_publisher(
                String, "/follow/controller", profile
            ).publish,
            node.create_publisher(String, "/follow/goal_mode", 10).publish,
        ),
        (
            node.create_publisher(GoalInfo, "/follow/expired", 1).publish,
            node.create_publisher(String, "/follow/search_status", 1).publish,
        ),
        node.create_publisher(PoseStamped, "/follow/search_goal", 1).publish,
    )


def remember_map(maps: deque[OccupancyGrid], message: OccupancyGrid) -> None:
    """Keep the latest occupancy grid for frontier selection."""
    maps.append(message)


def subscribe(
    node: Node,
    profile: QoSProfile,
    tracking: tuple[Tracking, float],
    maps: deque[OccupancyGrid],
) -> None:
    """Connect the request, viewpoint and search timer callbacks."""
    track, distance = tracking
    node.create_subscription(
        OccupancyGrid, "/map", partial(remember_map, maps), profile
    )
    node.create_subscription(
        GoalInfo, "/follow/enabled", track.enable, profile
    )
    node.create_subscription(
        PoseStamped, "/follow/failed_viewpoint", track.reject, 1
    )
    node.create_timer(0.2, partial(track.seek, distance, node))


def connect(node: Node, buffer: Buffer, distance: float, timeout: int) -> None:
    """Wire the planner and its simulated-time inputs."""
    profile = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    observations: deque[PoseStamped] = deque(maxlen=1)
    maps: deque[OccupancyGrid] = deque(maxlen=1)
    output = reports(node, profile)
    track = Track(
        [Session(Search(timeout))],
        (observations, Recent(Timed(node), GOAL_LIMIT)),
        (maps, Viewpoint(maps, buffer, node.get_logger().info)),
        output,
    )
    approach = partial(track, distance)
    if slam := node.declare_parameter("slam", value=False).value:
        subscribe(node, profile, (track, distance), maps)
    offer(
        node,
        buffer,
        (observations, track),
        Goal(Frontiers(maps, buffer, approach, output) if slam else approach),
    )


def offer(
    node: Node,
    buffer: Buffer,
    camera: tuple[deque[PoseStamped], Tracking],
    goal: Goal,
) -> None:
    """Publish goals from the latest eligible observation."""
    logger: Callable[[], RcutilsLogger] = node.get_logger
    observations, track = camera
    node.create_subscription(PoseStamped, "/target/pose", track.remember, 1)
    goals = Offered(
        observations,
        buffer,
        goal,
        (
            node.create_publisher(PoseStamped, "/goal_update", 1).publish,
            Recent(Timed(node)),
            logger().error,
        ),
    )
    node.create_timer(0.1, goals.publish)


def run(node: Node) -> None:
    """Keep the transform listener alive through the final callback."""
    buffer = Buffer(node=node)
    listener = TransformListener(buffer, node)
    try:
        connect(node, buffer, *parameters(node))
        rclpy.spin(node)
    finally:
        listener.unregister()


def parameters(node: Node) -> tuple[float, int]:
    """Read the stand-off distance and simulation timeout."""
    distance = float(node.declare_parameter("distance", 1.0).value)
    if not math.isfinite(distance) or distance <= 0:
        error = "Following distance must be finite and positive"
        raise ValueError(error)
    timeout = float(node.declare_parameter("search_timeout", 16.0).value)
    if not math.isfinite(timeout) or timeout <= OBSERVATION[-1] / 1e9:
        error = "Search timeout must exceed the target freshness interval"
        raise ValueError(error)
    return distance, math.ceil(timeout * 1e9)


def main() -> None:
    """Run the planner until the ROS node stops."""
    rclpy.init()
    node = rclpy.create_node("approached")
    with ExitStack() as resources:
        resources.callback(try_shutdown)
        resources.callback(node.destroy_node)
        with suppress(KeyboardInterrupt):
            run(node)


if __name__ == "__main__":
    main()
