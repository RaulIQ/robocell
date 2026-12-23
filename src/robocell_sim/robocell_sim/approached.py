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
from nav2_msgs.action import ComputePathToPose
from rclpy.action.client import ActionClient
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
from robocell_sim.robot.interfaces.seeking import Action, Seeking
from robocell_sim.robot.interfaces.viewing import Viewing
from robocell_sim.ros.implementations.clock.timed import Timed
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.implementations.pose.frontier import Frontiers
from robocell_sim.ros.implementations.pose.goal import Goal
from robocell_sim.ros.implementations.pose.navfn import NavFn
from robocell_sim.ros.implementations.pose.offered import Offered
from robocell_sim.ros.implementations.pose.predictive import Predictive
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
    _camera: tuple[Callable[[PoseStamped], None], Callable[[int], bool], Timed]
    _mapping: tuple[
        Sequence[OccupancyGrid],
        Viewing,
        Callable[..., None],
        tuple[Predictive, ...],
    ]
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
            for proposal in self._mapping[3]:
                proposal.stop(self._camera[2].now())
            self._reports.select("direct")
            self._active.write(session)

    @override
    def remember(self, message: PoseStamped) -> None:
        observations, eligible, clock = self._camera
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        if message.header.frame_id != "odom" or not eligible(stamp):
            return
        point = message.pose.position
        session = self._active.read()[0].remember(
            stamp, (point.x, point.y), strict=bool(self._mapping[3])
        )
        if session is not self._active.read()[0]:
            for proposal in self._mapping[3]:
                proposal.stop(clock.now())
            observations(message)
            self._active.write(session)

    @override
    def reject(self, message: PoseStamped) -> None:
        point = message.pose.position
        for proposal in self._mapping[3]:
            proposal.reject(
                Time.from_msg(message.header.stamp).nanoseconds,
                (point.x, point.y),
            )
        self._active.write(
            self._active.read()[0].reject(
                Time.from_msg(message.header.stamp).nanoseconds,
                (point.x, point.y),
            )
        )

    @override
    def seek(self, distance: float, node: Node) -> None:
        now = node.get_clock().now()
        maps, locate, report, proposals = self._mapping
        try:
            session, event = self._active.read()[0].advance(
                now.nanoseconds,
                distance,
                locate,
                mapped="predictive" if proposals and maps else bool(maps),
            )
        except (TransformException, UnreachableError) as error:
            report(str(error), throttle_duration_sec=2.0)
            return
        self._active.write(session)
        _Dispatch(proposals, maps)(now.nanoseconds, event)
        self._reports.notify(now, event)


@final
@dataclass(frozen=True)
class _Map:
    """Deliver a map through a callback with an explicit ROS signature."""

    _maps: Sequence[OccupancyGrid]
    _accept: Callable[[OccupancyGrid], None]
    _refresh: tuple[Callable[[], None], ...]

    def __call__(self, message: OccupancyGrid) -> None:
        """Replace the latest map."""
        if (
            self._refresh
            and self._maps
            and Time.from_msg(message.header.stamp)
            < Time.from_msg(self._maps[-1].header.stamp)
        ):
            return
        self._accept(message)
        for refresh in self._refresh:
            refresh()


@final
@dataclass(frozen=True)
class _Dispatch:
    """Pass only actual histories to the selected planner."""

    _proposals: tuple[Predictive, ...]
    _maps: Sequence[OccupancyGrid]

    def __call__(self, now: int, event: Action) -> None:
        for proposal in self._proposals:
            if event[0] == "predict":
                proposal(now, event[1], event[2], self._maps[-1])
            else:
                proposal.stop(now)


class _Planning(Protocol):
    """Connect the planner to a single ROS node."""

    def reports(self, profile: QoSProfile) -> Reports: ...
    def subscribe(
        self,
        profile: QoSProfile,
        tracking: tuple[Tracking, float],
        maps: deque[OccupancyGrid],
        *,
        predictive: bool,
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
        *,
        predictive: bool,
    ) -> None:
        """Connect the request, viewpoint and search timer callbacks."""
        track, distance = tracking
        refresh = partial(track.seek, distance, self._node)
        self._node.create_subscription(
            OccupancyGrid,
            "/map",
            _Map(maps, maps.append, (refresh,) if predictive else ()),
            profile,
        )
        self._node.create_subscription(
            GoalInfo, "/follow/enabled", track.enable, profile
        )
        self._node.create_subscription(
            PoseStamped, "/follow/failed_viewpoint", track.reject, 1
        )
        self._node.create_timer(0.1 if predictive else 0.2, refresh)

    @override
    def connect(self, buffer: Buffer, distance: float, timeout: int) -> None:
        """Wire the planner and its simulated-time inputs."""
        profile = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        observations, maps = (
            deque[PoseStamped](maxlen=1),
            deque[OccupancyGrid](maxlen=1),
        )
        output = self.reports(profile)
        slam = self._node.declare_parameter("slam", value=False).value
        proposals = (
            _Prediction(self._node)(buffer, distance, timeout) if slam else ()
        )
        track = Track(
            Latest((Session(Search(timeout)),)),
            (
                observations.append,
                Recent(
                    Timed(self._node),
                    OBSERVATION[-1] if proposals else GOAL_LIMIT,
                ),
                Timed(self._node),
            ),
            (
                maps,
                Viewpoint(maps, buffer, self._logger.info),
                self._logger.info,
                proposals,
            ),
            output,
        )
        if slam:
            self.subscribe(
                profile, (track, distance), maps, predictive=bool(proposals)
            )
        self.offer(
            buffer,
            (observations, track),
            Goal(
                Frontiers(maps, buffer, partial(track, distance), output)
                if slam
                else partial(track, distance)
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


@final
@dataclass(frozen=True)
class _Prediction:
    """Attach the planner only for explicitly selected SLAM recovery."""

    _node: Node

    def __call__(
        self, buffer: Buffer, distance: float, timeout: int
    ) -> tuple[Predictive, ...]:
        if not self._node.declare_parameter("predictive", value=False).value:
            return ()
        proposal = Predictive(
            NavFn(
                ActionClient(
                    self._node, ComputePathToPose, "/home/compute_path_to_pose"
                )
            ),
            (buffer, distance, timeout),
            (
                self._node.create_publisher(
                    String, "/follow/prediction", 10
                ).publish,
                self._node.create_publisher(
                    String, "/follow/directive", 10
                ).publish,
            ),
        )
        self._node.create_subscription(
            GoalInfo, "/follow/permit", proposal.permit, 10
        )
        return (proposal,)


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
