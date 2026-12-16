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
from std_msgs.msg import Bool, String

from robocell_sim.robot.implementations.detection.recent import Recent
from robocell_sim.robot.implementations.following.approached import Approached, route
from robocell_sim.robot.implementations.following.viewpoint import settled
from robocell_sim.ros.implementations.clock.timed import Timed
from robocell_sim.ros.implementations.pose.frontier import Frontiers, forward, inverse
from robocell_sim.ros.implementations.pose.goal import Goal
from robocell_sim.ros.implementations.pose.offered import Offered
from robocell_sim.ros.implementations.pose.unreachable import UnreachableError
from robocell_sim.ros.implementations.pose.viewpoint import search_pose
from robocell_sim.ros.messages import (
    Buffer,
    PoseStamped,
    TransformException,
    TransformListener,
)

rclpy.init()
node = rclpy.create_node("approached")
recent = Recent(Timed(node))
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


trail: deque[tuple[float, float]] = deque(maxlen=40)
history: deque[tuple[int, tuple[float, float]]] = deque(maxlen=64)
viewpoints: deque[PoseStamped] = deque(maxlen=1)
search = node.create_publisher(PoseStamped, "/follow/search_goal", 1)
status = node.create_publisher(String, "/follow/search_status", 1)
timeout = float(node.declare_parameter("search_timeout", 16.0).value)
if not math.isfinite(timeout) or timeout <= 0.5:
    raise ValueError("Search timeout must exceed the target freshness interval")


failed: list[tuple[float, float]] = []
enabled = False
controllers = node.create_publisher(
    String, "/follow/controller", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
)
modes = node.create_publisher(String, "/follow/goal_mode", 10)
mode = "direct"
direct = Approached(distance, history)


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
    points = route(trail, distance, target, robot)
    select("trail" if points else "direct")
    return points[0] if points else direct(target, robot)


def enable(message: Bool) -> None:
    """Discard search evidence when the operator ends a follow session."""
    global enabled
    enabled = message.data
    if not enabled:
        select("direct")
        trail.clear()
        failed.clear()
        history.clear()
        viewpoints.clear()


def reject(message: PoseStamped) -> None:
    """Exclude a blocked or already inspected viewpoint for this loss."""
    if (
        viewpoints and history and message.pose.position == viewpoints[-1].pose.position
        and Time.from_msg(message.header.stamp).nanoseconds >= history[-1][0]
    ):
        point = message.pose.position
        failed.append((point.x, point.y))
        viewpoints.clear()


def seek() -> None:
    """Offer a reachable viewpoint until reacquisition or the original deadline."""
    if not history or not maps:
        return
    now = node.get_clock().now()
    age = (now.nanoseconds - history[-1][0]) / 1e9
    if age < 0.5 or (observations and recent(Time.from_msg(observations[-1].header.stamp).nanoseconds)):
        return
    if age >= timeout:
        trail.clear()
        failed.clear()
        history.clear()
        viewpoints.clear()
        status.publish(String(data="search expired"))
        return
    if not viewpoints:
        try:
            robot = buffer.lookup_transform("map", "base_footprint", Time()).transform
            transform = buffer.lookup_transform("map", "odom", Time()).transform
            position = (robot.translation.x, robot.translation.y)
            previous = forward(history[0][1], transform)
            last = forward(history[-1][1], transform)
            if settled(inverse(previous, robot), inverse(last, robot), distance):
                return
            viewpoints.append(search_pose(maps[-1], position, previous, last, failed))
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
    stamp = Time.from_msg(observation.header.stamp)
    if observation.header.frame_id != "odom":
        return
    if observations:
        gap = (stamp - Time.from_msg(observations[-1].header.stamp)).nanoseconds
        if gap <= 0:
            return
    observations.append(observation)
    if slam and enabled:
        failed.clear()
        viewpoints.clear()
        point = observation.pose.position
        position = (point.x, point.y)
        if not trail or math.dist(position, trail[-1]) >= 0.1:
            trail.append(position)
        while history and stamp.nanoseconds - history[0][0] > 1_500_000_000:
            history.popleft()
        history.append((stamp.nanoseconds, position))


def remember_map(message: OccupancyGrid) -> None:
    """Keep the latest occupancy grid for frontier selection."""
    maps.append(message)


goal = Goal(approach)
goals = Offered(
    observations,
    buffer,
    Frontiers(maps, buffer, goal, report) if slam else goal,
    (output, recent, warn),
)
if slam:
    node.create_subscription(
        Bool, "/follow/enabled", enable, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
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
