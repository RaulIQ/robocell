"""Exercise the installed Spin behavior and velocity mux with a planar base."""

import json
import math
import subprocess
import time
from contextlib import ExitStack
from pathlib import Path

import pytest
import rclpy
from action_msgs.msg import GoalInfo
from geometry_msgs.msg import Point32, PolygonStamped, TransformStamped, Twist
from hamcrest import assert_that, equal_to
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import Spin
from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action.client import ActionClient
from rclpy.parameter import Parameter
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from robocell_sim.ros.implementations.command.navigation import Controls, Nav2
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from docs.following.test_target_plan import shutdown


def servers(stack: ExitStack) -> None:
    """Run the same behavior server and mux as follow.launch.xml."""
    config = Path(__file__).resolve().parents[2] / "src/robocell_sim/config/follow.yaml"
    for package, name, args in (
        ("nav2_behaviors", "behavior_server", ("-r", "cmd_vel:=/cmd_vel_nav")),
        ("twist_mux", "twist_mux", ("-r", "cmd_vel_out:=/cmd_vel")),
        (
            "nav2_lifecycle_manager",
            "lifecycle_manager",
            (
                "-r",
                "__node:=lifecycle_manager_navigation",
                "-p",
                "node_names:=[behavior_server]",
            ),
        ),
    ):
        process = subprocess.Popen(
            [
                f"/opt/ros/jazzy/lib/{package}/{name}",
                "--ros-args",
                "--params-file",
                str(config),
                *args,
                "--log-level",
                "error",
            ]
        )
        stack.callback(shutdown, process)


def local(blocked: bool) -> Costmap:
    """Supply either clear cells or an obstruction across the footprint."""
    grid = Costmap()
    grid.header.frame_id = "odom"
    grid.metadata.size_x = grid.metadata.size_y = 40
    grid.metadata.resolution = 0.05
    grid.metadata.origin.position.x = grid.metadata.origin.position.y = -1.0
    grid.data = [254 if blocked else 0] * 1600
    return grid


@pytest.mark.parametrize("blocked", [True, False])
def test_spin_respects_the_local_footprint_and_turns_in_place(*, blocked: bool) -> None:
    """Integrate actual mux commands and feed the resulting yaw back to Nav2."""
    with ExitStack() as stack:
        rclpy.init()
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node("spin_test")
        stack.callback(node.destroy_node)
        node.set_parameters([Parameter("use_sim_time", value=True)])
        clock = node.create_publisher(Clock, "/clock", 10)
        maps = node.create_publisher(
            Costmap,
            "/local_costmap/costmap_raw",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        occupancy = node.create_publisher(
            OccupancyGrid,
            "/local_costmap/costmap",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        nearby = OccupancyGrid()
        nearby.header.frame_id = "odom"
        nearby.info.width = nearby.info.height = 40
        nearby.info.resolution = 0.05
        nearby.info.origin.position.x = nearby.info.origin.position.y = -1.0
        nearby.data = [100 if blocked else 0] * 1600
        footprints = node.create_publisher(
            PolygonStamped, "/local_costmap/published_footprint", 1
        )
        odometry = node.create_publisher(Odometry, "/odometry/filtered", 10)
        manual = node.create_publisher(Twist, "/cmd_vel_manual", 1)
        directives = node.create_publisher(String, "/follow/directive", 10)
        commands: list[Twist] = [Twist()]
        requests: list[GoalInfo] = []
        reports: list[String] = []
        node.create_subscription(Twist, "/cmd_vel", commands.append, 10)
        node.create_subscription(GoalInfo, "/follow/enabled", requests.append, 1)
        node.create_subscription(String, "/follow/prediction", reports.append, 10)
        tf = TransformBroadcaster(node)
        robot = TransformStamped()
        robot.header.frame_id = "odom"
        robot.child_frame_id = "base_footprint"
        grid = local(blocked)
        footprint = PolygonStamped()
        footprint.header.frame_id = "odom"
        feedback = Odometry()
        feedback.header.frame_id = "odom"
        navigation = Nav2(node)
        client = navigation.navigation(
            navigation.client(), Controls(lambda: manual.publish(Twist()), lambda f: f)
        )
        action = ActionClient(node, Spin, "/spin")
        stack.callback(action.destroy)
        status = node.create_client(GetState, "/behavior_server/get_state")
        servers(stack)
        active = False
        state = (
            status.call_async(GetState.Request()) if status.service_is_ready() else None
        )
        start = time.monotonic()
        previous = start
        turn = 0.0
        requested = False
        sent = False
        while (now := time.monotonic()) < start + 20:
            turn += commands[-1].angular.z * (now - previous)
            previous = now
            stamp = Time(seconds=10 + now - start)
            clock.publish(Clock(clock=stamp.to_msg()))
            robot.header.stamp = stamp.to_msg()
            yaw = 2.92 + turn
            robot.transform.rotation.z = math.sin(yaw / 2)
            robot.transform.rotation.w = math.cos(yaw / 2)
            tf.sendTransform(robot)
            feedback.header.stamp = stamp.to_msg()
            feedback.pose.pose.orientation = robot.transform.rotation
            odometry.publish(feedback)
            footprint.header.stamp = grid.header.stamp = stamp.to_msg()
            footprint.polygon.points = [
                Point32(x=0.2 * math.cos(angle + yaw), y=0.2 * math.sin(angle + yaw))
                for angle in (0, math.pi / 2, math.pi, 3 * math.pi / 2)
            ]
            nearby.header.stamp = stamp.to_msg()
            occupancy.publish(nearby)
            maps.publish(grid)
            footprints.publish(footprint)
            for _ in range(10):
                rclpy.spin_once(node, timeout_sec=0.001)
            client.update()
            if state is None and status.service_is_ready():
                state = status.call_async(GetState.Request())
            if not active and state is not None and state.done():
                active = state.result().current_state.label == "active"
                if not active:
                    state = status.call_async(GetState.Request())
            if (
                not requested
                and active
                and footprints.get_subscription_count()
                and node.count_publishers("/cmd_vel")
                and manual.get_subscription_count() > 1
                and maps.get_subscription_count()
                and maps.wait_for_all_acked(Duration(seconds=0.1))
                and action.server_is_ready()
            ):
                client.toggle("follow")
                requested = True
            if requests and not sent:
                owner = bytes(requests[-1].goal_id.uuid).hex()
                tick = node.get_clock().now().nanoseconds
                for index, reason in enumerate(("claim", "scan")):
                    directives.publish(
                        String(
                            data=json.dumps(
                                [
                                    owner,
                                    tick - 700_000_000,
                                    tick + 15_300_000_000,
                                    tick + index,
                                    reason,
                                    [],
                                ]
                            )
                        )
                    )
                sent = True
            if reports and json.loads(reports[-1].data)["reason"] == "passive":
                break
        reasons = [json.loads(item.data)["reason"] for item in reports]
        print("blocked", blocked, "turn", turn, "reasons", reasons)
        assert_that(
            (
                reasons.count("scan"),
                reasons.count("passive"),
                "spin_accepted" not in reasons
                if blocked
                else "spin_succeeded" in reasons,
                turn == 0 if blocked else math.tau <= turn < math.tau + 0.12,
                all(command.linear == Twist().linear for command in commands),
                commands[-1].angular.z,
            ),
            equal_to((0 if blocked else 1, 1, True, True, True, 0.0)),
            "Spin did not stop safely or complete one measured in-place turn",
        )
