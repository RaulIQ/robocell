"""Published workshop markers and navigation poses."""

import math
import time
from pathlib import Path

import mujoco
import pytest
from ament_index_python.packages import get_package_share_directory
from hamcrest import assert_that, equal_to
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from robocell_sim.hardware.implementations.physics.scene import Scene
from robocell_sim.ros.implementations.command.manual import Twist
from robocell_sim.ros.implementations.wiring.targets import Marker, Targets
from robocell_sim.ros.messages import Buffer, PoseStamped, Vector3


def published(
    data: mujoco.MjData, name: str, overrides: tuple[float, ...]
) -> tuple[Marker, PoseStamped]:
    """Capture one simulation step on the marker and odometry topics."""
    markers: list[Marker] = []
    goals: list[PoseStamped] = []
    with Context() as context:
        node = Node(
            "workshop_boxes",
            context=context,
            parameter_overrides=[
                Parameter("fake_target", value=True),
                Parameter("fake_obstacle", value=True),
                Parameter("target_frame", value="odom"),
                *(Parameter("target_height", value=z) for z in overrides),
            ],
        )
        node.create_subscription(Marker, f"/{name}/marker", markers.append, 1)
        node.create_subscription(
            PoseStamped,
            "/goal_update" if name == "cube" else "/obstacle/ground_truth",
            goals.append,
            1,
        )
        capture(node, data, markers, goals)
    return markers[0], goals[0]


def capture(
    node: Node,
    data: mujoco.MjData,
    markers: list[Marker],
    goals: list[PoseStamped],
) -> None:
    """Drive the workshop once and wait for both ROS messages."""
    move = Targets(node, data)(Buffer(node=node))
    with SingleThreadedExecutor(context=node.context) as executor:
        executor.add_node(node)
        data.time = 3.125
        move(0.02)
        deadline = time.monotonic() + 2.0
        while (not markers or not goals) and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)


@pytest.mark.parametrize(
    ("name", "overrides", "size", "height"),
    [
        ("cube", (), (0.10, 0.10, 0.10), 0.05),
        ("obstacle", (), (0.20, 0.10, 0.30), 0.15),
        ("cube", (0.173,), (0.10, 0.10, 0.10), 0.173),
    ],
    ids=["cube", "obstacle", "raised"],
)
def test_markers_match_the_workshop_boxes_without_raising_goals(
    name: str,
    overrides: tuple[float, ...],
    size: tuple[float, float, float],
    height: float,
) -> None:
    """RViz needs full dimensions and the configured center above the floor."""
    model, data = Scene(
        Path(get_package_share_directory("robocell_sim")) / "models/waffle_pi",
        _corridor=False,
        _corner=False,
        _landmarks=False,
    )(0.71)
    marker, goal = published(data, name, overrides)
    body = model.body(f"follow_{name}")
    (box,) = (
        index
        for index in range(model.ngeom)
        if model.geom_bodyid[index] == body.id
        and model.geom_type[index] == mujoco.mjtGeom.mjGEOM_BOX
    )
    assert_that(
        (
            tuple(model.geom_size[box] * 2),
            (marker.scale.x, marker.scale.y, marker.scale.z),
            data.mocap_pos[body.mocapid.item(), 2],
            marker.pose.position.z,
            goal.pose.position.z,
            goal.header.frame_id,
            marker.header.frame_id,
            marker.header.stamp.sec,
            marker.header.stamp.nanosec,
        ),
        equal_to(
            (
                size,
                size,
                height,
                height,
                0.0,
                "odom",
                "base_footprint",
                3,
                125_000_000,
            )
        ),
        "the marker did not match the box independently of the planar goal",
    )


@pytest.mark.parametrize(
    ("linear", "angular", "speed", "turn"),
    [
        (0.427, 2.3, 0.26, 1.8),
        (-0.53, -3.1, -0.26, -1.8),
        (0.13, -0.7, 0.13, -0.7),
    ],
)
def test_cube_commands_respect_manual_limits(
    linear: float, angular: float, speed: float, turn: float
) -> None:
    """Use actual cube motion to check both signs of each limit."""
    model, data = Scene(
        Path(get_package_share_directory("robocell_sim")) / "models/waffle_pi",
        _corridor=False,
        _corner=False,
        _landmarks=False,
    )(0.37)
    with Context() as context:
        node = Node(
            "control",
            context=context,
            parameter_overrides=[
                Parameter("fake_target", value=True),
                Parameter("target_frame", value="odom"),
                Parameter("target_spawn", value=[-0.5, -2.5, 0.0]),
            ],
        )
        move = Targets(node, data)(Buffer(node=node))
        receive = next(
            sub.callback
            for sub in node.subscriptions
            if sub.topic_name == "/cube/cmd_vel"
        )
        receive(Twist(linear=Vector3(x=linear), angular=Vector3(z=angular)))
        move(0.1)
    index = model.body("follow_cube").mocapid.item()
    assert_that(
        (
            round(data.mocap_pos[index, 0] + 0.5, 9),
            round(data.mocap_quat[index, 3], 9),
        ),
        equal_to(
            (
                round(speed * 0.1 * math.cos(turn * 0.05), 9),
                round(math.sin(turn * 0.05), 9),
            )
        ),
        "the cube did not respect manual velocity limits",
    )
