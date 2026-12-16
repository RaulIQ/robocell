"""Mobile workshop bodies and their ROS command and pose topics."""

import math
from collections import deque
from collections.abc import Callable

import mujoco
from geometry_msgs.msg import Twist  # type: ignore[import-untyped]  # Jazzy ships this module without typing information
from rclpy.node import Node
from visualization_msgs.msg import Marker  # type: ignore[import-untyped]  # Jazzy ships this module without typing information

from robocell_sim.hardware.implementations.physics.cube import Cube
from robocell_sim.ros.implementations.pose.target import Target
from robocell_sim.ros.implementations.settings.declared import Declared
from robocell_sim.ros.interfaces.target import Goal
from robocell_sim.ros.messages import Buffer, PoseStamped


def spawn(
    node: Node, name: str, default: tuple[float, float, float]
) -> tuple[float, float, float]:
    """Read a finite planar spawn pose from ROS parameters."""
    values = tuple(
        float(value)
        for value in node.declare_parameter(name, list(default)).value
    )
    if len(values) != len(default) or not all(
        math.isfinite(value) for value in values
    ):
        error = f"{name} must contain finite x, y and yaw values"
        raise ValueError(error)
    return values[0], values[1], values[2]


def targets(
    node: Node,
    data: mujoco.MjData,
    buffer: Buffer,
    *,
    fake: bool,
) -> tuple[Goal, ...]:
    """Place enabled bodies and connect their commands."""
    settings = Declared(node)
    bodies: list[Goal] = []
    origin = pose(data)

    def place(name: str, cube: Cube, frame: str, topic: str) -> None:
        cube.place()
        mujoco.mj_forward(data.model, data)
        target = Target(
            cube,
            origin,
            (
                buffer,
                frame,
                node.create_publisher(PoseStamped, topic, 1),
                node.create_publisher(Marker, f"/{name}/marker", 1),
            ),
            deque(maxlen=1),
        )
        node.create_subscription(Twist, f"/{name}/cmd_vel", target.accept, 1)
        bodies.append(target)

    if fake:
        place(
            "cube",
            Cube(
                data,
                data.model.body("follow_cube").mocapid.item(),
                settings.number("target_height", 0.05),
                spawn(node, "target_spawn", (-0.5, -2.5, math.pi / 2)),
            ),
            settings.text("target_frame", "map"),
            settings.text("target_topic", "/goal_update"),
        )
    if settings.flag("fake_obstacle", default=False):
        place(
            "obstacle",
            Cube(
                data,
                data.model.body("follow_obstacle").mocapid.item(),
                0.15,
                spawn(node, "obstacle_spawn", (-0.8, -0.8, math.pi)),
            ),
            "odom",
            "/obstacle/ground_truth",
        )
    return tuple(bodies)


def pose(data: mujoco.MjData) -> tuple[float, float, float]:
    """Read the planar pose of the robot in the workshop."""
    return (
        float(data.qpos[0]),
        float(data.qpos[1]),
        2 * math.atan2(data.qpos[6], data.qpos[3]),
    )


def motion(
    data: mujoco.MjData, bodies: tuple[Goal, ...]
) -> Callable[[float], None]:
    """Update targets after physics and report each fresh pose at most at 5 Hz."""
    update = 0.0

    def move(elapsed: float) -> None:
        nonlocal update
        if elapsed <= 0 or not bodies:
            return
        for target in bodies:
            target.advance(elapsed)
        if data.time >= update:
            robot = pose(data)
            for target in bodies:
                target.publish(data.time, robot)
            update = data.time + 0.2

    return move
