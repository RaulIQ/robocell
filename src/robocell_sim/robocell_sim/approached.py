#!/usr/bin/env python3
"""Convert observed target positions into Nav2 follow goals."""

import math
from collections import deque
from collections.abc import Callable

import rclpy
from nav_msgs.msg import OccupancyGrid  # type: ignore[import-untyped]
from rclpy.impl.rcutils_logger import RcutilsLogger
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rclpy.utilities import try_shutdown
from std_msgs.msg import String

from robocell_sim.robot.implementations.detection.recent import (
    GOAL_LIMIT,
    OBSERVATION,
    Recent,
)
from robocell_sim.robot.implementations.following.approached import Approached, route
from robocell_sim.robot.implementations.following.search import Search
from robocell_sim.robot.implementations.following.viewpoint import settled
from robocell_sim.robot.interfaces.searching import Searching
from robocell_sim.ros.implementations.clock.timed import Timed
from robocell_sim.ros.implementations.pose.frontier import Frontiers, forward, inverse
from robocell_sim.ros.implementations.pose.goal import Goal
from robocell_sim.ros.implementations.pose.offered import Offered
from robocell_sim.ros.implementations.pose.unreachable import UnreachableError
from robocell_sim.ros.implementations.pose.viewpoint import search_pose
from robocell_sim.ros.messages import (
    Buffer,
    GoalInfo,
    PoseStamped,
    TransformException,
    TransformListener,
)

rclpy.init()
node = rclpy.create_node("approached")
clock = Timed(node)
recent = Recent(clock)
eligible = Recent(clock, GOAL_LIMIT)
node_logger: Callable[[], RcutilsLogger] = node.get_logger
warn: Callable[[str], None] = node_logger().error
destroy: Callable[[], None] = node.destroy_node
distance = float(node.declare_parameter("distance", 1.0).value)
if not math.isfinite(distance) or distance <= 0:
    error = "Following distance must be finite and positive"
    raise ValueError(error)
buffer = Buffer(node=node)
listener = TransformListener(buffer, node)
observations: deque[PoseStamped] = deque(maxlen=1)
maps: deque[OccupancyGrid] = deque(maxlen=1)
slam = bool(node.declare_parameter("slam", value=False).value)
output: Callable[[PoseStamped], None] = node.create_publisher(
    PoseStamped, "/goal_update", 1
).publish


viewpoints: deque[PoseStamped] = deque(maxlen=1)
search = node.create_publisher(PoseStamped, "/follow/search_goal", 1)
expired = node.create_publisher(GoalInfo, "/follow/expired", 1)
status = node.create_publisher(String, "/follow/search_status", 1)
timeout = float(node.declare_parameter("search_timeout", 16.0).value)
if not math.isfinite(timeout) or timeout <= OBSERVATION[-1] / 1e9:
    error = "Search timeout must exceed the target freshness interval"
    raise ValueError(error)


session: Searching = Search(math.ceil(timeout * 1e9))
enabled = GoalInfo()
controllers = node.create_publisher(
    String, "/follow/controller", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
)
modes = node.create_publisher(String, "/follow/goal_mode", 10)
mode = "direct"


def select(name: str) -> None:
    """Switch controllers only when the observed approach changes."""
    global mode
    if name != mode:
        mode = name
        controllers.publish(String(data="HomePath" if mode == "trail" else "FollowPath"))


def report(frontier: bool) -> None:
    """Report the map planner's choice for this approach."""
    modes.publish(String(data="frontier" if frontier else mode))


def approach(target: tuple[float, float], robot: tuple[float, float]) -> tuple[float, float]:
    """Use path steering along the measured trail and camera steering for direct goals."""
    history, trail, _ = session.track()
    points = route(trail, distance, target, robot)
    select("trail" if points else "direct")
    return points[0] if points else Approached(distance, history)(target, robot)


def enable(message: GoalInfo) -> None:
    """Start a distinct request from the earliest eligible cached sighting."""
    global enabled, session
    if message.goal_id != enabled.goal_id:
        select("direct")
        viewpoints.clear()
        track = session.stop()
        if (
            any(message.goal_id.uuid)
            and observations
            and Time.from_msg(observations[-1].header.stamp)
            >= Time.from_msg(message.stamp)
        ):
            point = observations[-1].pose.position
            track = track.remember(
                Time.from_msg(observations[-1].header.stamp).nanoseconds,
                (point.x, point.y),
            )
        enabled, session = message, track


def reject(message: PoseStamped) -> None:
    """Exclude a blocked or already inspected viewpoint for this loss."""
    global session
    if viewpoints and message.pose.position == viewpoints[-1].pose.position:
        point = message.pose.position
        candidate = session.reject(
            Time.from_msg(message.header.stamp).nanoseconds, (point.x, point.y)
        )
        if candidate is not session:
            session = candidate
            viewpoints.clear()


def seek() -> None:
    """Offer a reachable viewpoint until reacquisition or the original deadline."""
    global session
    now = node.get_clock().now()
    session, decision = session.advance(now.nanoseconds, mapped=bool(maps))
    if decision == "expire":
        expired.publish(
            GoalInfo(
                goal_id=enabled.goal_id,
                stamp=observations[-1].header.stamp,
            )
        )
        enable(GoalInfo())
        status.publish(String(data="search expired"))
    if decision != "viewpoint":
        return
    if not viewpoints:
        history, _, rejected = session.track()
        try:
            robot = buffer.lookup_transform("map", "base_footprint", Time()).transform
            transform = buffer.lookup_transform("map", "odom", Time()).transform
            previous = forward(history[0][1], transform)
            last = forward(history[-1][1], transform)
            if settled(inverse(previous, robot), inverse(last, robot), distance):
                return
            viewpoints.append(
                search_pose(
                    maps[-1],
                    (robot.translation.x, robot.translation.y),
                    previous,
                    last,
                    rejected,
                )
            )
        except (TransformException, UnreachableError) as error:
            node.get_logger().info(str(error), throttle_duration_sec=2.0)
            return
        point = viewpoints[-1].pose.position
        node.get_logger().info(f"Searching from viewpoint ({point.x:.2f}, {point.y:.2f})")
    pose = viewpoints[-1]
    pose.header.stamp = now.to_msg()
    search.publish(pose)


def remember(observation: PoseStamped) -> None:
    """Keep the latest observation received from the camera."""
    global session
    stamp = Time.from_msg(observation.header.stamp)
    if observation.header.frame_id != "odom" or not eligible(stamp.nanoseconds):
        return
    if observations:
        gap = (stamp - Time.from_msg(observations[-1].header.stamp)).nanoseconds
        if gap <= 0:
            return
    observations.append(observation)
    if slam and any(enabled.goal_id.uuid):
        viewpoints.clear()
        point = observation.pose.position
        session = session.remember(stamp.nanoseconds, (point.x, point.y))


def remember_map(message: OccupancyGrid) -> None:
    """Keep the latest occupancy grid for frontier selection."""
    maps.append(message)


goals = Offered(
    observations,
    buffer,
    Goal(Frontiers(maps, buffer, approach, report) if slam else approach),
    (output, recent, warn),
)
if slam:
    node.create_subscription(
        GoalInfo,
        "/follow/enabled",
        enable,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    node.create_subscription(PoseStamped, "/follow/failed_viewpoint", reject, 1)
    node.create_timer(0.2, seek)
    node.create_subscription(
        OccupancyGrid,
        "/map",
        remember_map,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
node.create_subscription(PoseStamped, "/target/pose", remember, 1)
node.create_timer(0.1, goals.publish)
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    destroy()
    try_shutdown()
