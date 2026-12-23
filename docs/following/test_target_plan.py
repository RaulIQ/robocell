"""Exercise the installed Home NavFn server on a mapped bend."""

import subprocess
import time
from contextlib import ExitStack
from math import dist
from pathlib import Path

import rclpy
from geometry_msgs.msg import TransformStamped
from hamcrest import assert_that, equal_to
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action.client import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from robocell_sim.ros.implementations.pose.navfn import NavFn
from rosgraph_msgs.msg import Clock
from tf2_ros import StaticTransformBroadcaster


def bend() -> OccupancyGrid:
    """Build a partition extending three metres into the map."""
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.width = 200
    grid.info.height = 100
    grid.info.resolution = 0.05
    grid.data = [
        100 if x == 122 and y < 60 else 0 for y in range(100) for x in range(200)
    ]
    return grid


def shutdown(process: subprocess.Popen[bytes]) -> None:
    """Bound teardown even if ROS stops responding."""
    process.terminate()
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait(timeout=5)


def test_the_map_planner_starts_at_the_marker_and_turns_around_a_wall() -> None:
    """The target lies outside the robot's local planning window."""
    with ExitStack() as stack:
        rclpy.init()
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node("target_plan_test")
        stack.callback(node.destroy_node)
        clock = node.create_publisher(Clock, "/clock", 10)
        maps = node.create_publisher(
            OccupancyGrid,
            "/home/map",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        robot = TransformStamped()
        robot.header.frame_id = "map"
        robot.child_frame_id = "base_footprint"
        robot.transform.translation.x = 0.625
        robot.transform.translation.y = 1.125
        tf = StaticTransformBroadcaster(node)
        tf.sendTransform(robot)
        grid = bend()
        maps.publish(grid)
        config = (
            Path(__file__).resolve().parents[2] / "src/robocell_sim/config/home.yaml"
        )
        for package, name in (
            ("nav2_planner", "planner_server"),
            ("nav2_lifecycle_manager", "lifecycle_manager"),
        ):
            process = subprocess.Popen(
                [
                    f"/opt/ros/jazzy/lib/{package}/{name}",
                    "--ros-args",
                    "-r",
                    "__ns:=/home",
                    "-r",
                    f"__node:={name}",
                    "--params-file",
                    str(config),
                    "--log-level",
                    "error",
                ]
            )
            stack.callback(shutdown, process)
        client = ActionClient(node, ComputePathToPose, "/home/compute_path_to_pose")
        stack.callback(client.destroy)
        service = NavFn(client)
        ticket = (b"follow", 1, 1, 1)
        ends = ((5.125, 1.125), (7.125, 1.125))
        area = frozenset((i % 200, i // 200) for i in range(len(grid.data)))
        updates: list[OccupancyGrid] = []
        node.create_subscription(
            OccupancyGrid, "/home/global_costmap/costmap", updates.append, 1
        )
        deadline = time.monotonic() + 15
        sent = False
        while time.monotonic() < deadline:
            tick = Clock()
            tick.clock = node.get_clock().now().to_msg()
            clock.publish(tick)
            rclpy.spin_once(node, timeout_sec=0.02)
            if not sent and client.server_is_ready() and updates:
                service.request(ticket, (grid, area), ends, 10**12)
                sent = True
            if sent and service.released():
                break
        points, reason = service.result(ticket, 2)
        service.request(ticket, (grid, area), (ends[0], (11.0, 0.0)), 10**12)
        outside = service.result(ticket, 3)
        assert_that(
            (
                reason,
                points[:1],
                len(points) > 1 and dist(points[1], ends[0]) <= grid.info.resolution,
                any(y >= 3.0 for _, y in points),
                outside,
            ),
            equal_to(("planned", (ends[0],), True, True, ((), "outside"))),
            "The live planner did not start at the target and round the wall",
        )
