"""Private Waffle Pi dynamics on a fixed simulation clock."""

from dataclasses import dataclass
from math import atan2, isfinite
from threading import Event
from typing import Protocol, final, override

import mujoco
import numpy as np
from geometry_msgs.msg import Twist, Vector3
from rclpy.node import Node
from robocell_lite import contracts as c
from robocell_sim.hardware.implementations.motor.actuated import Actuated
from robocell_sim.hardware.implementations.physics.cube import Cube
from robocell_sim.hardware.implementations.physics.joined import Joined
from robocell_sim.hardware.implementations.physics.periodic import Periodic
from robocell_sim.robot.implementations.drive.differential import Differential
from robocell_sim.robot.implementations.drive.limited import Limited
from robocell_sim.ros.implementations.clock.clocked import Clocked
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.implementations.motor.direct import Direct
from robocell_sim.ros.implementations.motor.measured import Measured
from robocell_sim.ros.implementations.physics.contacts import Contacts
from robocell_sim.ros.implementations.settings.declared import Declared
from robocell_sim.ros.implementations.wiring.advertised import Advertised
from robocell_sim.ros.implementations.wiring.plugged import Plugged
from robocell_sim.ros.implementations.wiring.sensors import Sensors
from robocell_sim.ros.implementations.wiring.wired import Wired
from robocell_sim.ros.messages import String

_STEP = 0.002
_Hit = tuple[int, c.Contact]


class _Trial(Protocol):
    """Advance the private simulation and expose evidence to its evaluator."""

    def advance(
        self,
        robot: c.Command,
        target: c.Command,
    ) -> tuple[_Hit, ...]: ...
    def world(self) -> c.World: ...


def _clock(data: mujoco.MjData) -> None:
    if data.model.opt.timestep != _STEP:
        message = "The Waffle Pi requires a 2 ms time step"
        raise ValueError(message)
    time = data.time
    if not isfinite(time) or time < 0 or round(time * 1e9) % 10_000_000:
        message = "The initial clock must lie on the 10 ms sensor grid"
        raise ValueError(message)


def _instruments(node: Node, data: mujoco.MjData) -> tuple[Direct, Joined]:
    _clock(data)
    imu = Sensors(data).inertial(Declared(node), Plugged(node).imu())
    if node.get_parameter("seed").value < 0:
        message = "A validation trial requires a nonnegative seed"
        raise ValueError(message)
    names = ("wheel_left_joint", "wheel_right_joint")
    pause = Event()
    shafts = (
        Actuated(data, "wheel_left", names[0], pause),
        Actuated(data, "wheel_right", names[1], pause),
    )
    joints = Measured(shafts, names, Wired(node).joints())
    return (
        Direct(shafts, Limited(Differential(0.033, 0.288), 7.88), Latest()),
        Joined(
            (
                Clocked(data, Advertised(node).clock()),
                imu,
                Periodic(data, 0.02, joints),
            )
        ),
    )


def _pose(data: mujoco.MjData) -> c.Pose:
    body = data.body("base_link")
    return c.Pose(
        float(body.xpos[0]),
        float(body.xpos[1]),
        atan2(body.xmat[3], body.xmat[0]),
    )


@final
@dataclass(frozen=True)
class _Onsets:
    """Collect native contact reports locally without publishing truth."""

    _data: mujoco.MjData
    _events: list[_Hit]

    def publish(self, message: String) -> None:
        """Identify the first touching instant at the physical sample rate."""
        self._events.append(
            (
                round(self._data.time * 1e9),
                _contact(message.data, _pose(self._data)),
            )
        )


def _contact(name: str, pose: c.Pose) -> c.Contact:
    if name == "follow_cube":
        return c.Contact("target", 0, pose, repeated=False)
    if name.startswith("wall_") and name[5:].isdecimal():
        return c.Contact("wall", int(name[5:]), pose, repeated=False)
    error = f"Unknown contact geometry {name}"
    raise ValueError(error)


def _actuate(
    drive: Direct,
    robot: c.Command,
    target: c.Command,
) -> tuple[float, float]:
    if not all(
        map(
            isfinite,
            (robot.linear, robot.angular, target.linear, target.angular),
        )
    ):
        message = "Validation commands must be finite"
        raise ValueError(message)
    drive.accept(
        Twist(
            linear=Vector3(x=float(robot.linear)),
            angular=Vector3(z=float(robot.angular)),
        )
    )
    drive.publish()
    return (
        max(-0.26, min(0.26, target.linear)),
        max(-1.8, min(1.8, target.angular)),
    )


@final
@dataclass(frozen=True, init=False)
class Physics(_Trial):
    """Private physical state and the three native sensor publications."""

    _data: mujoco.MjData
    _cube: Cube
    _instruments: tuple[Direct, Joined]
    _previous: Latest[frozenset[str]]

    def __init__(self, node: Node, data: mujoco.MjData, cube: Cube) -> None:
        """Bind a fresh, seeded workshop to one isolated ROS node."""
        object.__setattr__(self, "_data", data)
        object.__setattr__(self, "_cube", cube)
        object.__setattr__(self, "_instruments", _instruments(node, data))
        object.__setattr__(self, "_previous", Latest())

    @override
    def advance(self, robot: c.Command, target: c.Command) -> tuple[_Hit, ...]:
        """Hold the commands for five steps and publish the measurements."""
        drive, sensors = self._instruments
        velocity = _actuate(drive, robot, target)
        events: list[_Hit] = []
        contacts = Contacts(
            self._data.model,
            self._data,
            _Onsets(self._data, events),
            self._previous,
        )
        for _ in range(5):
            mujoco.mj_step(self._data.model, self._data)
            self._cube.move(velocity, _STEP)
            mujoco.mj_forward(self._data.model, self._data)
            contacts.publish()
        sensors.publish()
        return tuple(events)

    @override
    def world(self) -> c.World:
        """Read the true planar pose and actual body-frame twist for scoring."""
        velocity = np.empty(6)
        model = self._data.model
        mujoco.mj_objectVelocity(
            model,
            self._data,
            mujoco.mjtObj.mjOBJ_XBODY,
            model.body("base_link").id,
            velocity,
            1,
        )
        return c.World(
            _pose(self._data),
            c.Pose(*self._cube.pose()),
            c.Command(float(velocity[3]), float(velocity[2])),
        )
