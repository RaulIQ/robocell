#!/usr/bin/env python3
"""Entry point of robocell."""

from __future__ import annotations

import logging
import math
import multiprocessing
import threading
import time
from argparse import ArgumentParser, Namespace
from contextlib import ExitStack, suppress
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, final

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String  # type: ignore[import-untyped]  # ROS generates message modules without types
from tf2_ros import Buffer, TransformListener  # type: ignore[import-untyped]  # Jazzy ships this module without typing information

from robocell_sim.display.implementations.diagnostics import Diagnostics
from robocell_sim.display.implementations.viewport import Viewport
from robocell_sim.display.implementations.windows import Windows
from robocell_sim.hardware.implementations.imu.accumulated import Accumulated
from robocell_sim.hardware.implementations.imu.integrated import Integrated
from robocell_sim.hardware.implementations.physics.frames import Frames
from robocell_sim.hardware.implementations.physics.joined import Joined
from robocell_sim.hardware.implementations.physics.periodic import Periodic
from robocell_sim.hardware.implementations.physics.physical import Physical
from robocell_sim.hardware.implementations.physics.reported import Reported
from robocell_sim.hardware.implementations.physics.running import Running
from robocell_sim.hardware.implementations.physics.scene import Scene
from robocell_sim.hardware.implementations.physics.serviced import Serviced
from robocell_sim.hardware.implementations.physics.timeline import Timeline
from robocell_sim.robot.implementations.drive.differential import Differential
from robocell_sim.robot.implementations.drive.limited import Limited
from robocell_sim.robot.implementations.odometry.compared import Compared
from robocell_sim.robot.implementations.odometry.gyroscopic import Gyroscopic
from robocell_sim.ros.implementations.clock.clocked import Clocked
from robocell_sim.ros.implementations.clock.frozen import Frozen, SetBool
from robocell_sim.ros.implementations.clock.session import Session
from robocell_sim.ros.implementations.physics.contacts import Contacts
from robocell_sim.ros.implementations.pose.tracked import Tracked
from robocell_sim.ros.implementations.settings.declared import Declared
from robocell_sim.ros.implementations.wiring.advertised import Advertised
from robocell_sim.ros.implementations.wiring.plugged import Plugged
from robocell_sim.ros.implementations.wiring.sensors import Sensors
from robocell_sim.ros.implementations.wiring.targets import Targets
from robocell_sim.ros.implementations.wiring.wheels import Wheels
from robocell_sim.ros.implementations.wiring.wired import Wired

if TYPE_CHECKING:
    from collections.abc import Callable, Iterable, Iterator

    import mujoco
    from rclpy.node import Node

    from robocell_sim.display.implementations.windows import Views
    from robocell_sim.hardware.interfaces.report import Report
    from robocell_sim.robot.interfaces.odometry import Odometry
    from robocell_sim.ros.interfaces.motion import Motion
    from robocell_sim.ros.interfaces.stream import Stream

    Reading = tuple[tuple[int, int], Odometry]
    Activity = tuple[Callable[[], bool], Callable[[], bool]]


_RESOLUTION = 4096


@final
@dataclass(frozen=True)
class _Options:
    """Workshop options after removing ROS arguments."""

    _arguments: ArgumentParser

    def __call__(self) -> Namespace:
        """Validate simulator options."""
        arguments = self._arguments
        arguments.add_argument(
            "--fixture",
            choices=(
                "workshop",
                "bends",
                "junction",
                "late_partition",
                "middle_partition",
                "blocked",
                "continuous",
                "forked",
                "offset",
                "partitioned",
                "recessed",
                "screened",
                "short_partition",
                "single_bend",
                "single_bend_clear",
                "double_bend_clear",
            ),
            default="workshop",
        )
        for name, description in (
            (
                "interactive-rgbd",
                "Pace RGB-D rendering for interactive cube SLAM",
            ),
            ("headless", "Run without a MuJoCo viewer"),
            ("route", "Show the robot route"),
            ("camera", "Show the robot camera in a separate window"),
            ("corridor", "Extend the workshop with a U-shaped corridor"),
            ("corner", "Add the fixed corridor corner fixture"),
            ("landmarks", "Add visual and geometric localization landmarks"),
        ):
            arguments.add_argument(
                f"--{name}",
                nargs="?",
                const="true",
                default="false",
                choices=("true", "false"),
                help=description,
            )
        arguments.add_argument(
            "--duration",
            type=float,
            default=0.0,
            help="Wall duration in seconds, zero runs until interrupted",
        )
        arguments.add_argument("--robot-yaw", type=float, default=math.pi / 2)
        arguments.add_argument(
            "--rgb-decimation", type=int, choices=(1, 2), default=1
        )
        return _Validated(arguments)(remove_ros_args()[1:])


@final
@dataclass(frozen=True)
class _Validated:
    """Validation of run duration and the robot heading."""

    _arguments: ArgumentParser

    def __call__(self, values: list[str]) -> Namespace:
        """Reject invalid times or nonfinite angles."""
        arguments = self._arguments
        options = arguments.parse_args(values)
        if not math.isfinite(options.duration) or options.duration < 0:
            arguments.error("Duration must be finite and nonnegative")
        if not math.isfinite(options.robot_yaw):
            arguments.error("Robot yaw must be finite")
        return options


@final
@dataclass(frozen=True)
class _Reports:
    """Publish measurements at their simulated frequencies."""

    _node: Node
    _data: mujoco.MjData

    def __call__(self, joints: Report, images: Stream) -> Report:
        """Attach the clock, sensors, wheels and ground truth."""
        node, data = self._node, self._data
        bridge = Advertised(node)
        imu = Sensors(data).inertial(Declared(node), Plugged(node).imu())
        return Joined(
            (
                Periodic(data, 0.01, Clocked(data, bridge.clock())),
                Periodic(data, 0.01, imu),
                Periodic(data, 0.02, joints),
                Periodic(
                    data, 1 / 50, Tracked(data, "base_link", bridge.truth())
                ),
                Periodic(
                    data,
                    1 / 50,
                    Contacts(
                        data.model,
                        data,
                        node.create_publisher(String, "/contacts", 1),
                    ),
                ),
                Periodic(data, images.period(), images),
            )
        )


@final
@dataclass(frozen=True)
class _Simulation:
    """Physics and publication on a single ROS event loop."""

    _node: Node
    _pause: threading.Event
    _running: Activity

    def __call__(
        self,
        frames: Iterable[float],
        advance: Timeline,
        move: Motion,
        readings: Iterator[Reading],
    ) -> Iterator[Reading]:
        """Run complete frames until the window closes or ROS stops."""
        for elapsed in frames:
            if not self._node.context.ok() or not all(
                active() for active in self._running
            ):
                break
            rclpy.spin_once(self._node, timeout_sec=0)
            reading = next(readings)
            advance, duration = advance(elapsed)
            move = move(duration)
            if not self._pause.is_set():
                yield reading


@final
@dataclass(frozen=True)
class _Workshop:
    """Live resources and devices for one workshop."""

    _node: Node
    _data: mujoco.MjData
    _pause: threading.Event
    _views: Views

    def __call__(
        self,
        buffer: Buffer,
        images: Stream,
        frames: Iterable[float],
        running: Activity,
    ) -> None:
        """Wire the drive, targets and diagnostics to the simulation."""
        targets = Targets(self._node, self._data)
        move = targets(buffer)
        drive = Limited(Differential(0.033, 0.288), 7.88)
        direct, joints = Wheels(self._node)(self._data, self._pause, drive)
        gyro = Accumulated(self._data, 0)
        readings = Wheels(self._node).readings(
            _RESOLUTION,
            gyro,
            Gyroscopic(drive, _RESOLUTION, targets.pose(), (0, 0, 0.0)),
        )
        advance = _Clock(self._data, self._pause)(
            direct, _Reports(self._node, self._data)(joints, images)
        )
        with suppress(KeyboardInterrupt, ExternalShutdownException):
            Diagnostics(
                self._data,
                self._views,
                gyro,
                Compared(
                    drive,
                    _RESOLUTION,
                    0.3,
                    ((0, 0, 0.0, 0.0), (0, 0, 0.0, 0.0)),
                ),
            )(
                _Simulation(self._node, self._pause, running)(
                    frames, advance, move, readings
                )
            )


@final
@dataclass(frozen=True)
class _Clock:
    """Simulated time advanced by serviced physics steps."""

    _data: mujoco.MjData
    _pause: threading.Event

    def __call__(self, direct: Report, reports: Report) -> Timeline:
        """Integrate the gyro before publishing each physical step."""
        data = self._data
        physical = Integrated(Physical(data.model, data), data, "imu_gyro", 0)
        step = Serviced(Reported(physical, reports), direct, self._pause)
        return Timeline(
            data,
            self._pause,
            Running(step, data, self._pause, direct),
            data.time,
        )


@final
@dataclass(frozen=True)
class _Run:
    """Lifetime of ROS, the viewer and the camera thread."""

    _options: Namespace
    _data: mujoco.MjData
    _color: tuple[int, int]

    def __call__(self, views: Views) -> None:
        """Close the camera and viewer before releasing ROS."""
        pause = threading.Event()
        with Session() as running, ExitStack() as resources:
            node = rclpy.create_node("sim")
            buffer = Buffer(node=node)
            resources.callback(TransformListener(buffer, node).unregister)
            node.create_service(SetBool, "~/pause", Frozen(pause))
            display = resources.enter_context(
                Viewport(self._data, self._options, pause)(
                    Frames(
                        self._data.model.opt.timestep,
                        self._options.duration,
                        time.monotonic,
                        time.sleep,
                    )
                )
            )
            camera = (
                Sensors(self._data)
                .camera(
                    Wired(node),
                    self._color,
                    interactive=self._options.interactive_rgbd == "true",
                )
                .streaming()
            )
            _Workshop(node, self._data, pause, views)(
                buffer,
                resources.enter_context(camera),
                display,
                (running, camera.running),
            )


def main() -> None:
    """Compose the workshop and run it until the operator stops it."""
    options = _Options(
        ArgumentParser(description="Run the workshop simulator")
    )()
    model, data = Scene(
        Path(get_package_share_directory("robocell_sim")) / "models/waffle_pi",
        _corridor=options.corridor == "true",
        _corner=options.corner == "true",
        _landmarks=options.landmarks == "true",
    )(options.robot_yaw, options.fixture)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s")
    width, height = model.cam_resolution[model.camera("camera_rgb").id]
    color = (
        int(width) // options.rgb_decimation,
        int(height) // options.rgb_decimation,
    )
    with Windows(
        options, model, color, multiprocessing.get_context("fork")
    )() as views:
        _Run(options, data, color)(views)


if __name__ == "__main__":
    main()
