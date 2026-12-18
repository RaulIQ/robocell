#!/usr/bin/env python3
"""Convert observed target positions into Nav2 follow goals."""

import math
from collections import deque
from collections.abc import Callable, Sequence
from contextlib import ExitStack, suppress
from dataclasses import dataclass
from functools import partial
from typing import Protocol, final, override

import rclpy
from rclpy.impl.rcutils_logger import RcutilsLogger
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rclpy.utilities import try_shutdown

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
from robocell_sim.ros.implementations.latest import Latest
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
    OccupancyGrid,
    PoseStamped,
    String,
    TransformException,
    TransformListener,
)


@final
@dataclass(frozen=True)
class Track(Tracking):
    """Deliver ROS events to the session on the node's single event loop."""

    _active: Latest[Seeking]
    _camera: tuple[Callable[[PoseStamped], None], Callable[[int], bool]]
    _mapping: tuple[Sequence[OccupancyGrid], Viewing, Callable[..., None]]
    _reports: Reporting

    @override
    def __call__(self, distance: float, target: Point, robot: Point) -> Point:
        point, mode = self._active.read()[0].approach(distance, target, robot)
        self._reports.select(mode)
        return point

    @override
    def enable(self, message: GoalInfo) -> None:
        session = self._active.read()[0].enable(
            bytes(message.goal_id.uuid),
            Time.from_msg(message.stamp).nanoseconds,
        )
        if session is not self._active.read()[0]:
            self._reports.select("direct")
            self._active.write(session)

    @override
    def remember(self, message: PoseStamped) -> None:
        observations, eligible = self._camera
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        if message.header.frame_id == "odom" and eligible(stamp):
            point = message.pose.position
            session = self._active.read()[0].remember(stamp, (point.x, point.y))
            if session is not self._active.read()[0]:
                observations(message)
                self._active.write(session)

    @override
    def reject(self, message: PoseStamped) -> None:
        point = message.pose.position
        self._active.write(
            self._active.read()[0].reject(
                Time.from_msg(message.header.stamp).nanoseconds,
                (point.x, point.y),
            )
        )

    @override
    def seek(self, distance: float, node: Node) -> None:
        now = node.get_clock().now()
        maps, locate, report = self._mapping
        try:
            session, event = self._active.read()[0].advance(
                now.nanoseconds, distance, locate, mapped=bool(maps)
            )
        except (TransformException, UnreachableError) as error:
            report(str(error), throttle_duration_sec=2.0)
            return
        self._active.write(session)
        self._reports.notify(now, event)


@final
@dataclass(frozen=True)
class _Map:
    """Deliver a map through a callback with an explicit ROS signature."""

    _accept: Callable[[OccupancyGrid], None]

    def __call__(self, message: OccupancyGrid) -> None:
        """Replace the latest map."""
        self._accept(message)


class _Planning(Protocol):
    """Connect the planner to a single ROS node."""

    def reports(self, profile: QoSProfile) -> Reports: ...
    def subscribe(
        self,
        profile: QoSProfile,
        tracking: tuple[Tracking, float],
        maps: deque[OccupancyGrid],
    ) -> None: ...
    def connect(
        self, buffer: Buffer, distance: float, timeout: int
    ) -> None: ...
    def offer(
        self,
        buffer: Buffer,
        camera: tuple[deque[PoseStamped], Tracking],
        goal: Goal,
    ) -> None: ...


@final
@dataclass(frozen=True)
class _Plan(_Planning):
    """Connect the planner to a single ROS node."""

    _node: Node
    _logger: RcutilsLogger

    @override
    def reports(self, profile: QoSProfile) -> Reports:
        """Connect the Follow and Search publishers."""
        return Reports(
            Latest(("direct",)),
            (
                self._node.create_publisher(
                    String, "/follow/controller", profile
                ).publish,
                self._node.create_publisher(
                    String, "/follow/goal_mode", 10
                ).publish,
            ),
            (
                self._node.create_publisher(
                    GoalInfo, "/follow/expired", 1
                ).publish,
                self._node.create_publisher(
                    String, "/follow/search_status", 1
                ).publish,
            ),
            self._node.create_publisher(
                PoseStamped, "/follow/search_goal", 1
            ).publish,
        )

    @override
    def subscribe(
        self,
        profile: QoSProfile,
        tracking: tuple[Tracking, float],
        maps: deque[OccupancyGrid],
    ) -> None:
        """Connect the request, viewpoint and search timer callbacks."""
        track, distance = tracking
        self._node.create_subscription(
            OccupancyGrid, "/map", _Map(maps.append), profile
        )
        self._node.create_subscription(
            GoalInfo, "/follow/enabled", track.enable, profile
        )
        self._node.create_subscription(
            PoseStamped, "/follow/failed_viewpoint", track.reject, 1
        )
        self._node.create_timer(0.2, partial(track.seek, distance, self._node))

    @override
    def connect(self, buffer: Buffer, distance: float, timeout: int) -> None:
        """Wire the planner and its simulated-time inputs."""
        profile = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        observations: deque[PoseStamped] = deque(maxlen=1)
        maps: deque[OccupancyGrid] = deque(maxlen=1)
        output = self.reports(profile)
        track = Track(
            Latest((Session(Search(timeout)),)),
            (observations.append, Recent(Timed(self._node), GOAL_LIMIT)),
            (
                maps,
                Viewpoint(maps, buffer, self._logger.info),
                self._logger.info,
            ),
            output,
        )
        approach = partial(track, distance)
        if slam := self._node.declare_parameter("slam", value=False).value:
            self.subscribe(profile, (track, distance), maps)
        self.offer(
            buffer,
            (observations, track),
            Goal(
                Frontiers(maps, buffer, approach, output) if slam else approach
            ),
        )

    @override
    def offer(
        self,
        buffer: Buffer,
        camera: tuple[deque[PoseStamped], Tracking],
        goal: Goal,
    ) -> None:
        """Publish goals from the latest eligible observation."""
        observations, track = camera
        self._node.create_subscription(
            PoseStamped, "/target/pose", track.remember, 1
        )
        goals = Offered(
            observations,
            buffer,
            goal,
            (
                self._node.create_publisher(
                    PoseStamped, "/goal_update", 1
                ).publish,
                Recent(Timed(self._node)),
                self._logger.error,
            ),
        )
        self._node.create_timer(0.1, goals.publish)

    def __call__(self) -> None:
        """Keep the transform listener alive through the final callback."""
        buffer = Buffer(node=self._node)
        listener = TransformListener(buffer, self._node)
        try:
            self.connect(buffer, *_Parameters(self._node)())
            rclpy.spin(self._node)
        finally:
            listener.unregister()


def main() -> None:
    """Run the planner until the ROS node stops."""
    rclpy.init()
    node = rclpy.create_node("approached")
    with ExitStack() as resources:
        resources.callback(try_shutdown)
        resources.callback(node.destroy_node)
        with suppress(KeyboardInterrupt):
            logger: Callable[[], RcutilsLogger] = node.get_logger
            _Plan(node, logger())()


@final
@dataclass(frozen=True)
class _Parameters:
    """Check stand-off and expiry at node startup."""

    _node: Node

    def __call__(self) -> tuple[float, int]:
        """Read the stand-off distance and simulation timeout."""
        distance = float(self._node.declare_parameter("distance", 1.0).value)
        if not math.isfinite(distance) or distance <= 0:
            error = "Following distance must be finite and positive"
            raise ValueError(error)
        timeout = float(
            self._node.declare_parameter("search_timeout", 16.0).value
        )
        if not math.isfinite(timeout) or timeout <= OBSERVATION[-1] / 1e9:
            error = "Search timeout must exceed the target freshness interval"
            raise ValueError(error)
        return distance, math.ceil(timeout * 1e9)


if __name__ == "__main__":
    main()
