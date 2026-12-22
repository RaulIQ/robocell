"""Workshop wheel wiring from ROS velocity to measured encoder feedback."""

import math
import secrets
import sys
import tkinter as tk
from collections.abc import Iterator
from functools import partial
from pathlib import Path
from queue import SimpleQueue
from threading import Event

import mujoco
import pytest
import rclpy
from hamcrest import assert_that, equal_to
from rclpy.context import Context
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from robocell_sim.display.implementations.control.intent import Intent
from robocell_sim.display.implementations.control.keyboard import Keyboard
from robocell_sim.hardware.implementations.imu.accumulated import Accumulated
from robocell_sim.hardware.interfaces.report import Report
from robocell_sim.robot.implementations.command.held import Held
from robocell_sim.robot.implementations.drive.differential import Differential
from robocell_sim.robot.implementations.odometry.gyroscopic import Gyroscopic
from robocell_sim.ros.implementations.clock.timed import Timed
from robocell_sim.ros.implementations.command.manual import Manual, Twist
from robocell_sim.ros.implementations.imu.corrected import Corrected
from robocell_sim.ros.implementations.wiring.geared import Geared
from robocell_sim.ros.implementations.wiring.wheels import Wheels
from robocell_sim.ros.interfaces.calibration import Imu, JointState
from robocell_sim.ros.messages import Header, Odometry, Vector3

from robocell_sim import gyro, odometry
from test.kept import Kept


def created_node() -> Node:
    """Create a wheel node in an isolated domain."""
    context = Context()
    context.init(domain_id=secrets.randbelow(102))
    return Node(f"wheels{secrets.token_hex(4)}", context=context)


def built_scene() -> mujoco.MjData:
    """Built scene."""
    path = Path(__file__).parents[1] / "models/waffle_pi/workshop.xml"
    return mujoco.MjData(mujoco.MjModel.from_xml_path(str(path)))


def test_velocity_reaches_the_matching_wheels_and_stops_on_pause() -> None:
    """Keep the live velocity subscription and the pause watchdog together."""
    data, node, pause = built_scene(), created_node(), Event()
    direct, _ = Wheels(node)(data, pause, Differential(0.04, 0.3))
    receive = next(
        s.callback for s in node.subscriptions if s.topic_name == "/cmd_vel"
    )
    receive(Twist(linear=Vector3(x=0.16), angular=Vector3(z=0.4)))
    direct.publish()
    moving = tuple(data.ctrl.round(4))
    pause.set()
    direct.publish()
    assert_that(
        (moving, tuple(data.ctrl)),
        equal_to(((2.5, 5.5), (0.0, 0.0))),
        "wheel speeds did not follow the command or stop on pause",
    )


def test_encoder_readings_keep_the_latest_totals_between_frames() -> None:
    """Read each queued joint pair once and keep the last integrated pose."""
    data, node, drive = built_scene(), created_node(), Differential(0.04, 0.3)
    read = Wheels(node).readings(
        3592,
        Accumulated(data, 0),
        Gyroscopic(drive, 3592, (0.0, 0.0, 0.0), (0, 0, 0.0)),
    )
    receive = next(
        s.callback
        for s in node.subscriptions
        if s.topic_name == "/joint_states"
    )
    for second, angle in enumerate((math.pi / 4, math.pi)):
        receive(
            JointState(
                header=Header(stamp=Time(seconds=second).to_msg()),
                name=["wheel_right_joint", "wheel_left_joint"],
                position=[angle, angle / 2],
            )
        )
    counts, pose = next(read)
    assert_that(
        (counts, round(pose.position()[0], 6), next(read)),
        equal_to(((898, 1796), round(math.pi * 0.03, 6), (counts, pose))),
        "the encoder queue did not integrate each reading once",
    )


def test_replayed_joints_cannot_move_the_gyro_pose() -> None:
    """The gyro estimate must keep the last valid counts across a bad burst."""
    data, node = built_scene(), created_node()
    read = Wheels(node).readings(
        3584,
        Accumulated(data, 0),
        Gyroscopic(Differential(0.04, 0.3), 3584, (0.0, 0.0, 0.0), (0, 0, 0.0)),
    )
    receive = next(iter(node.subscriptions)).callback
    readings = []
    for stamp, angle in (
        (10_000, math.pi / 2),
        (10_000, -math.pi),
        (9_980, 2 * math.pi),
        (10_020, math.pi),
    ):
        receive(
            JointState(
                header=Header(stamp=Time(nanoseconds=stamp * 10**6).to_msg()),
                name=["wheel_right_joint", "wheel_left_joint"],
                position=[angle, angle],
            )
        )
        counts, pose = next(read)
        readings.append((counts, round(pose.position()[0], 9)))
    assert_that(
        readings,
        equal_to(
            [((896, 896), round(math.pi * 0.02, 9))] * 3
            + [((1792, 1792), round(math.pi * 0.04, 9))]
        ),
        "replayed wheel counts were not excluded from the gyro estimate",
    )


def controls(data: mujoco.MjData, node: Node) -> tuple[Keyboard, Kept, Report]:
    """Route manual commands to the live velocity subscription."""
    direct, _ = Wheels(node)(data, Event(), Differential(0.04, 0.3))
    topic = Kept(
        next(
            s.callback for s in node.subscriptions if s.topic_name == "/cmd_vel"
        )
    )
    manual = Manual(node.context, (topic,))
    commands: SimpleQueue[Held] = SimpleQueue()
    commands.put(Held(frozenset(), frozenset(), 0.16, 0.4))
    focus = Event()
    focus.set()
    return (
        Keyboard(
            tk.Tk(useTk=False),
            commands,
            (focus, {}),
            lambda: manual(Intent(commands)().velocity()),
        ),
        topic,
        direct,
    )


def arrow(key: str) -> "tk.Event[tk.Misc]":
    """Create an arrow press for the panel."""
    event: tk.Event[tk.Misc] = tk.Event()
    event.keysym = key
    return event


def test_manual_commands_replace_the_latest_twist_and_stop() -> None:
    """Panel input and incoming twists share a single pair of actuators."""
    data = built_scene()
    keyboard, topic, direct = controls(data, created_node())
    targets = []
    for send in (
        partial(keyboard.press, arrow("Up")),
        partial(topic.publish, Twist(linear=Vector3(x=0.08))),
        partial(
            topic.publish,
            Twist(linear=Vector3(x=-0.16), angular=Vector3(z=0.4)),
        ),
        partial(keyboard.press, arrow("Left")),
        keyboard.stop,
    ):
        send()
        direct.publish()
        targets.append(tuple(data.ctrl))
    assert_that(
        targets,
        equal_to(
            [(4.0, 4.0), (2.0, 2.0), (-5.5, -2.5), (2.5, 5.5), (0.0, 0.0)]
        ),
        "wheel targets did not follow successive commands through Stop",
    )


def feed(
    readings: Iterator[JointState],
    node: Node,
    **_options: object,
) -> None:
    """Deliver one wheel capture with gravity to the active subscribers."""
    try:
        joints = next(readings)
    except StopIteration as exhausted:
        raise ExternalShutdownException from exhausted
    receive = {s.topic_name: s.callback for s in node.subscriptions}
    receive["/joint_states"](joints)
    if "/imu" in receive:
        receive["/imu"](
            Imu(header=joints.header, linear_acceleration=Vector3(z=9.81)),
        )


def configure(
    patch: pytest.MonkeyPatch, options: tuple[str, ...], names: tuple[str, str]
) -> None:
    """Provide two captures 20 ms apart without using a running simulator."""
    readings = (
        JointState(
            header=Header(stamp=Time(nanoseconds=index * 20_000_000).to_msg()),
            name=list(names),
            position=[0.0, index * 0.713],
            velocity=[0.0, 0.0],
        )
        for index in (0, 1)
    )
    patch.setattr(
        sys,
        "argv",
        [
            "test",
            "--ros-args",
            *(arg for option in options for arg in ("-p", option)),
        ],
    )
    patch.setattr(rclpy, "spin_once", partial(feed, readings))


@pytest.mark.parametrize(
    ("names", "options", "geometry"),
    [
        (("wheel_left_joint", "wheel_right_joint"), (), (0.033, 0.288, 4096)),
        (
            ("port", "starboard"),
            (
                "wheel_radius:=0.041",
                "wheel_separation:=0.317",
                "resolution:=1733",
                "left_joint:=port",
                "right_joint:=starboard",
            ),
            (0.041, 0.317, 1733),
        ),
    ],
    ids=["workshop", "experiment"],
)
def test_odometry_uses_the_selected_wheels_and_calibration(
    names: tuple[str, str],
    options: tuple[str, ...],
    geometry: tuple[float, float, int],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Nonintegral counts distinguish the two encoder resolutions."""
    configure(monkeypatch, options, names)
    messages: list[Odometry] = []
    monkeypatch.setattr(Geared, "pose", lambda _: Kept(messages.append))
    odometry.main()
    twist = messages[-1].twist.twist
    radius, track, resolution = geometry
    tick = math.tau / resolution
    velocity = round(0.713 / tick) * tick * radius / 0.02
    assert_that(
        (round(twist.linear.x, 10), round(twist.angular.z, 10)),
        equal_to((round(velocity / 2, 10), round(velocity / track, 10))),
        "published motion did not follow the selected encoder calibration",
    )


@pytest.mark.parametrize(
    ("names", "options"),
    [
        (("wheel_left_joint", "wheel_right_joint"), ()),
        (("fore", "aft"), ("left_joint:=fore", "right_joint:=aft")),
    ],
    ids=["workshop", "experiment"],
)
def test_gyro_calibrates_from_its_own_joint_selection(
    names: tuple[str, str],
    options: tuple[str, ...],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Allow a gyro experiment independent of the drive configuration."""
    configure(monkeypatch, (*options, "samples:=2", "duration:=0.017"), names)
    calibrated = Event()
    monkeypatch.setattr(Timed, "now", lambda _: 20_000_000)
    monkeypatch.setattr(Corrected, "publish", lambda _: calibrated.set())
    gyro.main()
    assert_that(
        calibrated.is_set(),
        equal_to(obj=True),
        "gyro calibration did not recognize both stationary wheels",
    )
