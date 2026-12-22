"""Mobile workshop bodies and their ROS command and pose topics."""

import math
from dataclasses import dataclass, replace
from typing import Protocol, final, override

import mujoco
from geometry_msgs.msg import Twist
from rclpy.node import Node
from visualization_msgs.msg import Marker  # type: ignore[import-untyped]  # Jazzy ships this module without typing information

from robocell_sim.hardware.implementations.physics.cube import Cube
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.implementations.pose.cube import Cube as Projection
from robocell_sim.ros.implementations.pose.target import Target
from robocell_sim.ros.implementations.settings.declared import Declared
from robocell_sim.ros.interfaces.motion import Motion
from robocell_sim.ros.interfaces.target import Goal
from robocell_sim.ros.interfaces.topic import Topic
from robocell_sim.ros.messages import Buffer, PoseStamped

__all__ = ["Marker", "Targets"]


class _Placement(Protocol):
    """A robot pose anchored in the simulation."""

    def pose(self) -> tuple[float, float, float]:
        """Determine the planar position and heading."""
        ...


@final
@dataclass(frozen=True)
class Targets(_Placement):
    """Workshop bodies attached to command and pose topics."""

    _node: Node
    _data: mujoco.MjData

    @override
    def pose(self) -> tuple[float, float, float]:
        """Read the planar pose of the robot in the workshop."""
        return (
            float(self._data.qpos[0]),
            float(self._data.qpos[1]),
            2 * math.atan2(self._data.qpos[6], self._data.qpos[3]),
        )

    def __call__(self, buffer: Buffer) -> Motion:
        """Place the enabled bodies and connect their commands."""
        node, data = self._node, self._data
        settings = Declared(node)
        place = _Place(node, data, self.pose(), buffer)
        spawn = _Spawn(node)
        bodies: list[Goal] = []
        if settings.flag("fake_target", default=False):
            bodies.append(
                place(
                    "cube",
                    Cube(
                        data,
                        data.model.body("follow_cube").mocapid.item(),
                        settings.number("target_height", 0.05),
                        spawn("target_spawn", (-0.5, -2.5, math.pi / 2)),
                    ),
                    settings.text("target_frame", "map"),
                    settings.text("target_topic", "/goal_update"),
                )
            )
        if settings.flag("fake_obstacle", default=False):
            bodies.append(
                place(
                    "obstacle",
                    Cube(
                        data,
                        data.model.body("follow_obstacle").mocapid.item(),
                        0.15,
                        spawn("obstacle_spawn", (-0.8, -0.8, math.pi)),
                    ),
                    "odom",
                    "/obstacle/ground_truth",
                )
            )
        return _Moving(data, self, tuple(bodies), 0.0)


@final
@dataclass(frozen=True)
class _Spawn:
    """Configured starting position and orientation."""

    _node: Node

    def __call__(
        self, name: str, default: tuple[float, float, float]
    ) -> tuple[float, float, float]:
        """Read a finite planar spawn pose from ROS parameters."""
        values = tuple(
            float(value)
            for value in self._node.declare_parameter(name, list(default)).value
        )
        if len(values) != len(default) or not all(
            math.isfinite(value) for value in values
        ):
            error = f"{name} must contain finite x, y and yaw values"
            raise ValueError(error)
        return values[0], values[1], values[2]


@final
@dataclass(frozen=True)
class _Place:
    """A body placed relative to the initial robot pose."""

    _node: Node
    _data: mujoco.MjData
    _origin: tuple[float, float, float]
    _buffer: Buffer

    def __call__(self, name: str, cube: Cube, frame: str, topic: str) -> Goal:
        """Place the cube and subscribe to its velocity commands."""
        cube.place()
        model = self._data.model
        mujoco.mj_forward(model, self._data)
        body = model.body(f"follow_{name}")
        (half,) = model.geom_size[
            (model.geom_bodyid == body.id)
            & (model.geom_type == mujoco.mjtGeom.mjGEOM_BOX)
        ]
        x, y, z = 2 * half
        target = Target(
            cube,
            self._origin,
            (
                self._buffer,
                frame,
                self._node.create_publisher(PoseStamped, topic, 1),
                _Display(
                    self._node.create_publisher(Marker, f"/{name}/marker", 1),
                    (x, y, z),
                    self._data.mocap_pos[body.mocapid.item(), 2],
                ),
            ),
            Latest(),
        )
        self._node.create_subscription(
            Twist, f"/{name}/cmd_vel", target.accept, 1
        )
        return target


@final
@dataclass(frozen=True)
class _Display:
    """The RViz box for a placed workshop body."""

    _topic: Topic
    _size: tuple[float, float, float]
    _height: float

    def __call__(
        self, cube: Projection, robot: tuple[float, float, float], moment: float
    ) -> None:
        """Show the physical dimensions at the configured center height."""
        self._topic.publish(
            cube.marker(robot, moment, size=self._size, height=self._height)
        )


@final
@dataclass(frozen=True)
class _Moving(Motion):
    """Targets publishing their latest poses at most five times a second."""

    _data: mujoco.MjData
    _robot: _Placement
    _bodies: tuple[Goal, ...]
    _deadline: float

    @override
    def __call__(self, elapsed: float) -> Motion:
        advancing = self._bodies and elapsed > 0
        if advancing:
            for target in self._bodies:
                target.advance(elapsed)
        if advancing and self._data.time >= self._deadline:
            robot = self._robot.pose()
            for target in self._bodies:
                target.publish(self._data.time, robot)
            return replace(self, _deadline=self._data.time + 0.2)
        return self
