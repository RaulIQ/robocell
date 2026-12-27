"""Private ROS sensors and fixed-step Waffle Pi dynamics."""

from __future__ import annotations

from dataclasses import dataclass
from queue import SimpleQueue
from threading import Event
from time import monotonic
from typing import TYPE_CHECKING, final, override
from uuid import uuid4

import mujoco
from geometry_msgs.msg import Twist, Vector3
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from robocell_sim.hardware.implementations.motor.actuated import Actuated
from robocell_sim.hardware.implementations.physics.joined import Joined
from robocell_sim.hardware.implementations.physics.periodic import Periodic
from robocell_sim.robot.implementations.drive.differential import Differential
from robocell_sim.robot.implementations.drive.limited import Limited
from robocell_sim.robot.implementations.odometry.started import Started
from robocell_sim.ros.implementations.clock.clocked import Clocked
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.implementations.motor.direct import Direct
from robocell_sim.ros.implementations.motor.measured import Measured
from robocell_sim.ros.implementations.physics.contacts import Contacts
from robocell_sim.ros.implementations.wiring.advertised import Advertised
from robocell_sim.ros.implementations.wiring.geared import Geared
from robocell_sim.ros.implementations.wiring.wired import Wired
from robocell_sim.ros.interfaces.topic import Topic

if TYPE_CHECKING:
    from contextlib import ExitStack

    from robocell_sim.hardware.implementations.physics.cube import Cube
    from robocell_sim.robot.interfaces.travel import Travel
    from robocell_sim.ros.messages import Header

_NAMES = ("wheel_left_joint", "wheel_right_joint")
_DRIVE = Differential(0.033, 0.288)
_STEP = 0.002
_TURN = 3.2


@final
@dataclass(frozen=True)
class _Stop(Topic):
    """Latch STOP when a physical contact reaches the robot."""

    _pause: Event

    @override
    def publish(self, message: object, /) -> None:
        self._pause.set()


@final
@dataclass(frozen=True)
class _Network:
    """Private ROS endpoints scoped to one episode."""

    _stack: ExitStack

    def __call__(self) -> tuple[Node, SingleThreadedExecutor]:
        """Keep trial sensors out of the ordinary robot namespace."""
        context = Context()
        context.init(args=[])
        self._stack.callback(context.try_shutdown)
        node = Node(
            f"recovery_{uuid4().hex}",
            context=context,
            use_global_arguments=False,
            cli_args=[
                "--ros-args",
                "-r",
                "/joint_states:=~/joint_states",
                "-r",
                "/clock:=~/clock",
            ],
        )
        self._stack.callback(node.destroy_node)
        executor = SingleThreadedExecutor(context=context)
        self._stack.callback(executor.shutdown, timeout_sec=1.0)
        executor.add_node(node)
        return node, executor


@final
@dataclass(frozen=True)
class _Feedback:
    """Integrate only wheel messages acquired at this simulation time."""

    _executor: SingleThreadedExecutor
    _counts: SimpleQueue[tuple[int, int, float, Header]]
    _travel: Latest[Travel]

    def __call__(self, stamp: float) -> Travel:
        """Wait for one wheel pair while physics is stationary."""
        _Await(self._executor, self._counts)(stamp)
        left, right, time, _ = self._counts.get_nowait()
        if round(time * 1e9) != round(stamp * 1e9):
            message = f"Stale ROS joint feedback at {stamp} s"
            raise ValueError(message)
        travel = self._travel.read()[0].read(left, right, time)
        self._travel.write(travel)
        return travel


@final
@dataclass(frozen=True)
class _Await:
    """Bound ROS delivery without advancing physics."""

    _executor: SingleThreadedExecutor
    _counts: SimpleQueue[tuple[int, int, float, Header]]

    def __call__(self, stamp: float) -> None:
        """Fail the episode when an encoder message is missing."""
        deadline = monotonic() + 2.0
        while self._counts.empty():
            if monotonic() >= deadline:
                message = f"Missing ROS joint feedback at {stamp} s"
                raise TimeoutError(message)
            self._executor.spin_once(timeout_sec=0.05)


@final
@dataclass(frozen=True)
class _Motion:
    """One local velocity source and the workshop's bounded physical drive."""

    _data: mujoco.MjData
    _drive: Direct
    _step: _Step
    _feedback: _Feedback

    def __call__(self, linear: float, angular: float) -> Travel:
        """Run five 20 ms encoder periods for one decision."""
        self._drive.accept(
            Twist(linear=Vector3(x=linear), angular=Vector3(z=angular))
        )
        time = round(self._data.time, 3)
        velocity = 0.25 if time < _TURN else -0.25 if time < 2 * _TURN else 0.0
        for _ in range(5):
            for _ in range(10):
                self._step(velocity)
            travel = self._feedback(self._data.time)
        return travel


@final
@dataclass(frozen=True)
class _Step:
    """One bounded wheel update and native integration step."""

    _scene: tuple[mujoco.MjData, Cube]
    _drive: Direct
    _sensors: Joined

    def __call__(self, velocity: float) -> None:
        """Integrate both bodies before sampling the physical sensors."""
        data, cube = self._scene
        self._drive.publish()
        mujoco.mj_step(data.model, data)
        cube.move((velocity, 0.0), _STEP)
        mujoco.mj_forward(data.model, data)
        self._sensors.publish()


@final
@dataclass(frozen=True)
class Trial:
    """Scoped physical trial with a dedicated sensor network."""

    _stack: ExitStack

    def __call__(self, data: mujoco.MjData, cube: Cube) -> _Motion:
        """Bind the physical model to a fresh, private ROS graph."""
        if data.model.opt.timestep != _STEP:
            message = "Waffle Pi physics requires a 2 ms time step"
            raise ValueError(message)
        node, executor = _Network(self._stack)()
        counts: SimpleQueue[tuple[int, int, float, Header]] = SimpleQueue()
        Geared(node, _NAMES, 4096, "odom").count(counts)
        initial = Started(_DRIVE, 4096, (0.0, 0.0, 0.0), (0, 0, 0.0))
        drive, sensors = _Instruments(self._stack)(node, data)
        return _Motion(
            data,
            drive,
            _Step((data, cube), drive, sensors),
            _Feedback(executor, counts, Latest((initial,))),
        )


@final
@dataclass(frozen=True)
class _Time:
    """Pause command aging while physics waits for sensor delivery."""

    _data: mujoco.MjData

    def __call__(self) -> float:
        return round(self._data.time, 9)


@final
@dataclass(frozen=True)
class _Instruments:
    """Native Waffle Pi drive, feedback and stop signal."""

    _stack: ExitStack

    def __call__(
        self, node: Node, data: mujoco.MjData
    ) -> tuple[Direct, Joined]:
        """Stop the same drives on contact and episode teardown."""
        pause = Event()
        shafts = (
            Actuated(data, "wheel_left", _NAMES[0], pause),
            Actuated(data, "wheel_right", _NAMES[1], pause),
        )
        drive = Direct(shafts, Limited(_DRIVE, 7.88), Latest(), _Time(data))
        self._stack.callback(drive.publish)
        self._stack.callback(pause.set)
        return drive, Joined(
            (
                Contacts(data.model, data, _Stop(pause)),
                Periodic(data, 0.01, Clocked(data, Advertised(node).clock())),
                Periodic(
                    data, 0.02, Measured(shafts, _NAMES, Wired(node).joints())
                ),
            )
        )
