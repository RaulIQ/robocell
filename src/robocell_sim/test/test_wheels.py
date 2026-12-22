"""Workshop wheel wiring from ROS velocity to measured encoder feedback."""

import math
import secrets
from pathlib import Path
from threading import Event

import mujoco
from hamcrest import assert_that, equal_to
from rclpy.context import Context
from rclpy.node import Node
from rclpy.time import Time
from robocell_sim.hardware.implementations.imu.accumulated import Accumulated
from robocell_sim.robot.implementations.drive.differential import Differential
from robocell_sim.robot.implementations.odometry.gyroscopic import Gyroscopic
from robocell_sim.ros.implementations.command.manual import Twist
from robocell_sim.ros.implementations.wiring.wheels import Wheels
from robocell_sim.ros.interfaces.calibration import JointState
from robocell_sim.ros.messages import Header, Vector3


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
