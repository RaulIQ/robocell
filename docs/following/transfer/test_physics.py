"""Fixed-step validation against a real Waffle Pi and isolated ROS topics."""

from __future__ import annotations

from contextlib import contextmanager
from math import nan, pi
from pathlib import Path
from time import monotonic
from typing import TYPE_CHECKING

import mujoco
import pytest
from hamcrest import (
    assert_that,
    contains_exactly,
    equal_to,
    greater_than,
    is_not,
)
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from robocell_sim.hardware.implementations.physics.cube import Cube
from robocell_sim.hardware.implementations.physics.scene import Scene
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState

if TYPE_CHECKING:
    from collections.abc import Generator

try:
    from robocell_lite import contracts as c

    from docs.following.transfer.physics import Physics
except ModuleNotFoundError as error:
    if error.name != "robocell_lite":
        raise
    pytestmark = pytest.mark.skip(reason="Optional RoboCell Lite is absent")


@contextmanager
def node(*seeds: int) -> Generator[Node, None, None]:
    """Isolate one trial from ROS command line arguments and prior IMU state."""
    with Context() as context:
        origin = Node(
            "trial",
            context=context,
            use_global_arguments=False,
            parameter_overrides=[Parameter("seed", value=s) for s in seeds],
        )
        try:
            yield origin
        finally:
            origin.destroy_node()


def models() -> Path:
    """Locate the original workshop assets."""
    return Path(__file__).parents[3] / "src/robocell_sim/models/waffle_pi"


def workshop() -> mujoco.MjData:
    """Start a native Waffle Pi pointing north."""
    return Scene(
        models(),
        _corridor=False,
        _corner=False,
        _landmarks=False,
    )(pi / 2)[1]


def marker(data: mujoco.MjData, x: float = 1.15) -> Cube:
    """Place a real mocap cube in the test scene."""
    cube = Cube(
        data,
        data.model.body("follow_cube").mocapid.item(),
        0.05,
        (x, 0, 0),
    )
    cube.place()
    mujoco.mj_forward(data.model, data)
    return cube


@pytest.mark.parametrize("seeds", [(), (-5,)])
def test_random_imu_fallback_is_rejected(seeds: tuple[int, ...]) -> None:
    """The full-side trial must have a reproducible IMU seed."""
    data = workshop()
    with node(*seeds) as origin, pytest.raises(ValueError, match="seed"):
        Physics(origin, data, marker(data))


def test_nonstandard_time_steps_are_rejected() -> None:
    """Thirty hertz or configurable model pacing would drift off the grid."""
    data = workshop()
    data.model.opt.timestep = 0.003
    with node(407) as origin, pytest.raises(ValueError, match="step"):
        Physics(origin, data, marker(data))


def test_a_partial_start_cannot_silence_joint_feedback() -> None:
    """An off-grid start would miss every 20 ms joint publication."""
    data = workshop()
    data.time = 0.006
    with node(847) as origin, pytest.raises(ValueError, match="clock"):
        Physics(origin, data, marker(data))


def test_the_clock_has_fifty_steps_per_decision() -> None:
    """Use a nonzero starting epoch and do not round the model state."""
    data = workshop()
    data.time = 3.58
    with node(342) as origin:
        physics = Physics(origin, data, marker(data))
        for _ in range(10):
            physics.advance(c.Command(0, 0), c.Command(0.13, 0))
    assert_that(
        round(data.time * 1e9),
        equal_to(3_680_000_000),
        "The decision did not advance 100 ms",
    )


def test_straight_speed_is_measured_in_the_robot_frame() -> None:
    """Northbound forward speed is measured along the world y axis."""
    data = workshop()
    with node(316) as origin:
        physics = Physics(origin, data, marker(data))
        physics.advance(c.Command(0.21, 0), c.Command(0, 0))
        world = physics.world()
    assert_that(
        (world.robot.x, world.robot.y, world.velocity.linear),
        equal_to(
            (
                data.qpos[0],
                data.qpos[1],
                pytest.approx(data.qvel[1], abs=1e-5),
            )
        ),
        "World evidence did not match the integrated pose and body velocity",
    )


def test_a_turn_moves_the_actual_body() -> None:
    """Wheel motion must rotate the robot under MuJoCo dynamics."""
    data = workshop()
    with node(641) as origin:
        physics = Physics(origin, data, marker(data))
        for _ in range(80):
            physics.advance(c.Command(0, 0.8), c.Command(0, 0))
        world = physics.world()
    assert_that(
        (world.robot.yaw > pi / 2 + 0.3, world.velocity.angular),
        equal_to((True, pytest.approx(data.qvel[5], abs=1e-5))),
        "The simulated turn did not reach the body pose and angular rate",
    )


def test_a_stop_brakes_the_robot() -> None:
    """Stopping leaves a measurable braking distance."""
    data = workshop()
    with node(492) as origin:
        physics = Physics(origin, data, marker(data))
        for _ in range(60):
            physics.advance(c.Command(0.19, 0), c.Command(0, 0))
        before = physics.world()
        for _ in range(50):
            physics.advance(c.Command(0, 0), c.Command(0, 0))
        after = physics.world()
    assert_that(
        (
            before.velocity.linear,
            after.robot.y,
            after.velocity.linear,
        ),
        contains_exactly(
            greater_than(0.15),
            greater_than(before.robot.y),
            pytest.approx(0, abs=0.005),
        ),
        "The robot did not brake from positive speed",
    )


@pytest.mark.parametrize("sign", [-1, 1])
def test_command_bounds_reach_the_actuators_and_target(sign: int) -> None:
    """Oversized commands use physical limits in both directions."""
    data = workshop()
    with node(541) as origin:
        physics = Physics(origin, data, marker(data))
        physics.advance(c.Command(3 * sign, 0), c.Command(2 * sign, 9 * sign))
        pose = physics.world().target
    assert_that(
        (*data.ctrl, pose.x, pose.yaw),
        equal_to(
            pytest.approx(
                (7.88 * sign, 7.88 * sign, 1.15 + 0.0026 * sign, 0.018 * sign),
                abs=1e-6,
            )
        ),
        "The actuators or cube did not respect native caps",
    )


def test_a_bad_target_command_cannot_advance_physics() -> None:
    """Fail before a non-finite target velocity contaminates the run."""
    data = workshop()
    with node(915) as origin:
        physics = Physics(origin, data, marker(data))
        with pytest.raises(ValueError, match="finite"):
            physics.advance(c.Command(0.14, 0), c.Command(nan, 0))
    assert_that(
        data.time,
        equal_to(0),
        "Invalid target input did not halt the trial",
    )


def collisions() -> mujoco.MjData:
    """Index the native east wall and enable contacts on the cube box."""
    spec = mujoco.MjSpec.from_file(str(models() / "workshop.xml"))
    spec.geom("wall_east").name = "wall_17"
    box = spec.body("follow_cube").geoms[0]
    box.contype = box.conaffinity = 1
    return mujoco.MjData(spec.compile())


def test_wall_contact_is_reported_at_the_first_substep_only() -> None:
    """A persistent physical contact must remain one onset at 500 Hz."""
    data = collisions()
    data.qpos[0] = 2.87
    data.time = 5.82
    with node(186) as origin:
        physics = Physics(origin, data, marker(data))
        events = physics.advance(c.Command(0.1, 0), c.Command(0, 0))
        events += physics.advance(c.Command(0.1, 0), c.Command(0, 0))
    assert_that(
        [(stamp, hit.body, hit.index, hit.repeated) for stamp, hit in events],
        equal_to([(5_822_000_000, "wall", 17, False)]),
        "The evaluator did not record exactly one indexed wall contact",
    )


def test_the_same_wall_can_be_hit_again_after_separation() -> None:
    """A later contact with the same geometry has its own onset."""
    data = collisions()
    with node(582) as origin:
        physics = Physics(origin, data, marker(data))
        events = []
        for x in (2.87, 2.48, 2.87):
            data.qpos[0] = x
            data.qvel[:] = 0
            events.extend(physics.advance(c.Command(0, 0), c.Command(0, 0)))
    assert_that(
        [stamp for stamp, _ in events],
        equal_to([2_000_000, 22_000_000]),
        "Separation did not reset the wall contact",
    )


def test_a_moving_target_is_not_a_wall() -> None:
    """An intersecting mocap cube is identified even with a stationary robot."""
    data = collisions()
    with node(186) as origin:
        physics = Physics(origin, data, marker(data, 0.102))
        events = physics.advance(c.Command(0, 0), c.Command(-0.2, 0))
    assert_that(
        [(event.body, event.index) for _, event in events],
        equal_to([("target", 0)]),
        "The physical target was not reported as target zero",
    )


def test_target_crossing_is_timestamped_inside_the_sensor_period() -> None:
    """The box reaches the camera housing after two free substeps."""
    data = collisions()
    with node(179) as origin:
        physics = Physics(origin, data, marker(data, 0.1365))
        events = physics.advance(c.Command(0, 0), c.Command(-0.2, 0))
    assert_that(
        [(stamp, hit.body) for stamp, hit in events],
        equal_to([(6_000_000, "target")]),
        "The first overlapping target pose was not stamped at 6 ms",
    )


def test_a_contact_is_not_acted_on_before_its_physical_time() -> None:
    """The cube first touches the robot on the final 2 ms sample."""
    speeds = []
    for distance in (0.1373, 0.3):
        data = collisions()
        with node(314) as origin:
            physics = Physics(origin, data, marker(data, distance))
            physics.advance(c.Command(0, 0), c.Command(-0.2, 0))
            speeds.append(physics.world().velocity.linear)
    assert_that(
        speeds[0],
        equal_to(speeds[1]),
        "The robot did not remain undisturbed through its last free step",
    )


def test_no_truth_or_external_control_is_connected() -> None:
    """The controller obtains only measured channels from the physics node."""
    data = workshop()
    with node(333) as origin:
        physics = Physics(origin, data, marker(data))
        physics.advance(c.Command(0, 0), c.Command(0, 0))
        counts = (
            origin.count_publishers("/ground_truth/odom"),
            origin.count_publishers("/contacts"),
            origin.count_subscribers("/cmd_vel"),
        )
    assert_that(counts, equal_to((0, 0, 0)), "Private physics was not isolated")


def samples(seed: int) -> tuple[list[Clock], list[Imu], list[JointState]]:
    """Collect four complete periods from live ROS subscriptions."""
    with (
        node(seed) as origin,
        SingleThreadedExecutor(context=origin.context) as executor,
    ):
        executor.add_node(origin)
        data = workshop()
        physics = Physics(origin, data, marker(data))
        clocks, imu, joints = subscribe(origin)
        for _ in range(4):
            physics.advance(c.Command(0.15, -0.07), c.Command(0, 0))
        deadline = monotonic() + 2
        while monotonic() < deadline and (
            len(clocks),
            len(imu),
            len(joints),
        ) != (4, 4, 2):
            executor.spin_once(timeout_sec=0.02)
        return clocks, imu, joints


def subscribe(origin: Node) -> tuple[list[Clock], list[Imu], list[JointState]]:
    """Observe the three native sensor publications."""
    clocks: list[Clock] = []
    imu: list[Imu] = []
    joints: list[JointState] = []
    origin.create_subscription(Clock, "/clock", clocks.append, 10)
    origin.create_subscription(Imu, "/imu", imu.append, qos_profile_sensor_data)
    origin.create_subscription(JointState, "/joint_states", joints.append, 10)
    return clocks, imu, joints


def test_native_sensors_publish_their_physical_timestamps() -> None:
    """The IMU and encoders preserve the simulation clock."""
    clocks, imu, joints = samples(678)
    assert_that(
        (
            [Time.from_msg(m.clock).nanoseconds for m in clocks],
            [Time.from_msg(m.header.stamp).nanoseconds for m in imu],
            [Time.from_msg(m.header.stamp).nanoseconds for m in joints],
        ),
        equal_to(
            ([10_000_000, 20_000_000, 30_000_000, 40_000_000],) * 2
            + ([20_000_000, 40_000_000],)
        ),
        "The clock, IMU or joints did not keep their native cadence",
    )


def test_the_same_seed_replays_the_same_native_sensor_messages() -> None:
    """Each reset must build a fresh physical model and noisy sensor."""
    assert_that(
        samples(851),
        equal_to(samples(851)),
        "Seeded physics did not repeat",
    )


def test_a_different_seed_changes_imu_noise() -> None:
    """The validation harness must use the seed supplied to ROS."""
    assert_that(
        samples(853)[1],
        is_not(equal_to(samples(851)[1])),
        "IMU noise did not vary with the seed",
    )
