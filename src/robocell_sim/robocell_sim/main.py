#!/usr/bin/env python3
"""Entry point of robocell."""

import logging
import math
import multiprocessing
import os
import pty
import queue
import secrets
import termios
import threading
import time
import tty
from argparse import ArgumentParser
from collections import deque
from contextlib import ExitStack, suppress
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist  # type: ignore[import-untyped]  # Jazzy ships this module without typing information
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.utilities import remove_ros_args, try_shutdown
from sensor_msgs.msg import JointState  # type: ignore[import-untyped]
from std_msgs.msg import Header, String  # type: ignore[import-untyped]  # ROS generates message modules without types
from tf2_ros import Buffer, TransformListener  # type: ignore[import-untyped]  # Jazzy ships this module without typing information
from visualization_msgs.msg import Marker  # type: ignore[import-untyped]  # Jazzy ships this module without typing information

from robocell_sim.display.implementations.camera.screen import Screen
from robocell_sim.display.implementations.control.toggled import Toggled
from robocell_sim.display.implementations.lidar.beams import Beams
from robocell_sim.display.implementations.lidar.dots import Dots
from robocell_sim.display.implementations.lidar.polar import Polar
from robocell_sim.display.implementations.lidar.scanned import Scanned
from robocell_sim.display.implementations.maps.survey import Survey
from robocell_sim.display.implementations.route.window import Window
from robocell_sim.hardware.implementations.camera.pinhole import Pinhole
from robocell_sim.hardware.implementations.imu.accumulated import Accumulated
from robocell_sim.hardware.implementations.imu.gaussian import Gaussian
from robocell_sim.hardware.implementations.imu.integrated import Integrated
from robocell_sim.hardware.implementations.imu.noisy import Noisy
from robocell_sim.hardware.implementations.imu.sensed import Sensed
from robocell_sim.hardware.implementations.lidar.directed import Directed
from robocell_sim.hardware.implementations.lidar.raycast import Raycast
from robocell_sim.hardware.implementations.lidar.rplidar import Rplidar
from robocell_sim.hardware.implementations.lidar.serving import Serving
from robocell_sim.hardware.implementations.motor.actuated import Actuated
from robocell_sim.hardware.implementations.physics.cube import Cube
from robocell_sim.hardware.implementations.physics.joined import Joined
from robocell_sim.hardware.implementations.physics.periodic import Periodic
from robocell_sim.hardware.implementations.physics.physical import Physical
from robocell_sim.hardware.implementations.physics.reported import Reported
from robocell_sim.hardware.implementations.physics.running import Running
from robocell_sim.hardware.implementations.physics.serviced import Serviced
from robocell_sim.hardware.implementations.uart.named import Named
from robocell_sim.hardware.implementations.uart.terminal import Terminal
from robocell_sim.hardware.interfaces.device import Device
from robocell_sim.hardware.interfaces.report import Report
from robocell_sim.robot.implementations.drive.differential import Differential
from robocell_sim.robot.implementations.drive.limited import Limited
from robocell_sim.robot.implementations.lidar.placed import Placed
from robocell_sim.robot.implementations.odometry.compared import Compared
from robocell_sim.robot.implementations.odometry.gyroscopic import Gyroscopic
from robocell_sim.robot.interfaces.odometry import Odometry
from robocell_sim.robot.interfaces.slip import Slip
from robocell_sim.ros.implementations.camera.shared import Shared
from robocell_sim.ros.implementations.camera.streamed import Streamed
from robocell_sim.ros.implementations.clock.clocked import Clocked
from robocell_sim.ros.implementations.clock.frozen import Frozen, SetBool
from robocell_sim.ros.implementations.imu.sampled import Sampled
from robocell_sim.ros.implementations.motor.direct import Direct
from robocell_sim.ros.implementations.motor.measured import Measured
from robocell_sim.ros.implementations.physics.contacts import Contacts
from robocell_sim.ros.implementations.pose.target import Target
from robocell_sim.ros.implementations.pose.tracked import Tracked
from robocell_sim.ros.implementations.settings.declared import Declared
from robocell_sim.ros.implementations.wiring.advertised import Advertised
from robocell_sim.ros.implementations.wiring.geared import Geared
from robocell_sim.ros.implementations.wiring.plugged import Plugged
from robocell_sim.ros.implementations.wiring.wired import Wired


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


arguments = ArgumentParser(description="Run the workshop simulator")
for name, description in (
    ("interactive-rgbd", "Pace RGB-D rendering for interactive cube SLAM"),
    ("headless", "Run without a MuJoCo viewer"),
    ("route", "Show the robot route"),
    ("camera", "Show the robot camera in a separate window"),
    ("radar", "Show the lidar scan"),
    ("survey", "Show the maps by true pose and odometry"),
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
_MIN_RANGE = 0.15
_MAX_RANGE = 12.0
arguments.add_argument("--lidar-range-max", type=float, default=_MAX_RANGE)
arguments.add_argument(
    "--scan-source", choices=("lidar", "depth"), default="lidar"
)
arguments.add_argument("--robot-yaw", type=float, default=math.pi / 2)
arguments.add_argument("--rgb-decimation", type=int, choices=(1, 2), default=1)
options = arguments.parse_args(remove_ros_args()[1:])
if not math.isfinite(options.duration) or options.duration < 0:
    arguments.error("Duration must be finite and nonnegative")
if not math.isfinite(options.robot_yaw):
    arguments.error("Robot yaw must be finite")
if not _MIN_RANGE < options.lidar_range_max <= _MAX_RANGE:
    arguments.error("Maximum lidar range must be above 0.15 m and at most 12 m")
scene = "workshop_landmarks" if options.landmarks == "true" else "workshop"
if options.corridor == "true":
    scene = "workshop_corridor"
elif options.corner == "true":
    scene = "workshop_corner"
model = mujoco.MjModel.from_xml_path(
    f"{get_package_share_directory('robocell_sim')}/models/waffle_pi/{scene}.xml"
)
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, model.key("start").id)
data.qpos[3:7] = (
    math.cos(options.robot_yaw / 2),
    0,
    0,
    math.sin(options.robot_yaw / 2),
)
mujoco.mj_forward(model, data)
pause = threading.Event()
beams = threading.Event()


key = Toggled({ord(" "): pause, ord("9"): beams})

drive = Limited(Differential(0.033, 0.288), 7.88)
encoders = (0, 0)
gyro = Accumulated(data, 0)
logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s")
log = logging.getLogger("robocell")
moment = 0.0
clock = 0.0
odometry: Odometry = Gyroscopic(
    drive,
    4096,
    (data.qpos[0], data.qpos[1], 2 * math.atan2(data.qpos[6], data.qpos[3])),
    (0, 0, 0.0),
)
slip: Slip = Compared(drive, 4096, 0.3, ((0, 0, 0.0, 0.0), (0, 0, 0.0, 0.0)))
route = (
    Window(multiprocessing.get_context("fork").Queue())
    if options.route == "true"
    else None
)
if route is not None:
    multiprocessing.get_context("fork").Process(
        target=route.show, daemon=True
    ).start()
sample = 0.0
width, height = model.cam_resolution[model.camera("camera_rgb").id]
columns, rows = model.cam_resolution[model.camera("camera_depth").id]
interactive = options.interactive_rgbd == "true"
depth = (int(columns), int(rows))
color = (
    int(width) // options.rgb_decimation, int(height) // options.rgb_decimation
)
camera = (
    Screen(
        multiprocessing.get_context("fork").Queue(maxsize=2),
        model,
        "camera_rgb",
        color,
    )
    if options.camera == "true"
    else None
)
if camera is not None:
    multiprocessing.get_context("fork").Process(
        target=camera.show, daemon=True
    ).start()
lens = Pinhole(
    math.radians(model.cam_fovy[model.camera("camera_rgb").id]), *color
)
projection = Pinhole(
    math.radians(model.cam_fovy[model.camera("camera_depth").id]), *depth
)
log.info("Camera sees through the intrinsics %s", lens.matrix())
shot = 0.0
reach = (_MIN_RANGE, options.lidar_range_max)
lidar = Raycast(model, data, "base_scan", reach)
radar = (
    Polar(multiprocessing.get_context("fork").Queue(maxsize=2), reach[1])
    if options.radar == "true" and options.scan_source == "lidar"
    else None
)
if radar is not None:
    multiprocessing.get_context("fork").Process(
        target=radar.show, daemon=True
    ).start()
scan = 0.0
atlas = (
    Survey(multiprocessing.get_context("fork").Queue())
    if options.survey == "true" and options.scan_source == "lidar"
    else None
)
if atlas is not None:
    multiprocessing.get_context("fork").Process(
        target=atlas.show, daemon=True
    ).start()
survey = 0.0
ranges = tuple(math.inf for _ in range(360))

rclpy.init()
with (
    suppress(KeyboardInterrupt, ExternalShutdownException),
    ExitStack() as resources,
):
    node = rclpy.create_node("sim")
    bridge = Advertised(node)
    memory = os.environ.get("ROBOCELL_CAMERA_MEMORY")
    harness = (
        Shared(Path(memory), resources)
        if memory and node.resolve_topic_name("/camera/image_raw") == "/sim/camera/image_raw"
        else Wired(node)
    )
    settings = Declared(node)
    targets = []
    update = 0.0
    origin = (float(data.qpos[0]), float(data.qpos[1]), odometry.heading())
    buffer = Buffer(node=node)
    listener = TransformListener(buffer, node)
    fake = settings.flag("fake_target", default=False)
    if fake:
        cube = Cube(
            data,
            model.body("follow_cube").mocapid.item(),
            settings.number("target_height", 0.05),
            spawn(node, "target_spawn", (-0.5, -2.5, math.pi / 2)),
        )
        cube.place()
        mujoco.mj_forward(model, data)
        target = Target(
            cube,
            origin,
            (
                buffer,
                settings.text("target_frame", "map"),
                node.create_publisher(
                    PoseStamped,
                    settings.text("target_topic", "/goal_update"),
                    1,
                ),
                node.create_publisher(Marker, "/cube/marker", 1),
            ),
            deque(maxlen=1),
        )
        targets.append(target)
        node.create_subscription(Twist, "/cube/cmd_vel", target.accept, 1)
    if settings.flag("fake_obstacle", default=False):
        obstacle = Cube(
            data,
            model.body("follow_obstacle").mocapid.item(),
            0.15,
            spawn(node, "obstacle_spawn", (-0.8, -0.8, math.pi)),
        )
        obstacle.place()
        mujoco.mj_forward(model, data)
        moving = Target(
            obstacle,
            origin,
            (
                buffer,
                "odom",
                node.create_publisher(PoseStamped, "/obstacle/ground_truth", 1),
                node.create_publisher(Marker, "/obstacle/marker", 1),
            ),
            deque(maxlen=1),
        )
        targets.append(moving)
        node.create_subscription(Twist, "/obstacle/cmd_vel", moving.accept, 1)
    counts: queue.SimpleQueue[tuple[int, int, float, Header]] = (
        queue.SimpleQueue()
    )
    names = ("wheel_left_joint", "wheel_right_joint")
    Geared(node, names, 4096, "odom").count(counts)
    node.create_service(SetBool, "~/pause", Frozen(pause))
    seed = settings.whole("seed", -1)
    if seed < 0:
        seed = secrets.randbits(31)
    generator = np.random.default_rng(seed)
    x, y, z = generator.normal(0.0, settings.number("gyro_bias", 0.0075), 3)
    log.info(
        "Gyro of the IMU board is biased by %.5f, %.5f and %.5f rad/s about "
        "x, y and z with the seed %d",
        x,
        y,
        z,
        seed,
    )
    imu = Noisy(
        Sensed(data, "imu_gyro", "imu_accelerometer"),
        Gaussian(
            (float(x), float(y), float(z)),
            settings.number("gyro_noise", 0.001),
            generator,
        ),
        Gaussian(
            (0.0, 0.0, 0.0),
            settings.number("accelerometer_noise", 0.02),
            generator,
        ),
    )
    serial: Report = Joined(())
    if options.scan_source == "lidar":
        master, slave = pty.openpty()
        tty.setraw(slave)
        attributes = termios.tcgetattr(slave)
        attributes[4] = termios.B115200
        attributes[5] = termios.B115200
        termios.tcsetattr(slave, termios.TCSANOW, attributes)
        os.set_blocking(master, False)
        state: queue.SimpleQueue[tuple[Device, bytes, float]]
        state = queue.SimpleQueue()
        state.put(
            (
                Rplidar(
                    Directed(data, "base_scan", reach),
                    (False, 0.0, 0),
                    (b"", data.time),
                ),
                b"",
                time.monotonic(),
            )
        )
        log.info(
            "RPLIDAR A1 standard SCAN is available on %s at 115200 baud",
            os.ttyname(slave),
        )

        resources.enter_context(os.fdopen(master, "rb+", buffering=0))
        resources.enter_context(os.fdopen(slave, "rb+", buffering=0))
        resources.enter_context(
            Named(
                Path(
                    settings.text(
                        "lidar_port",
                        str(Path.home() / ".ros" / "robocell-lidar"),
                    )
                ),
                os.ttyname(slave),
            ).binding()
        )
        serial = Serving(data, Terminal(master), state, 65536)
    viewer = (
        resources.enter_context(
            mujoco.viewer.launch_passive(model, data, key_callback=key)
        )
        if options.headless == "false"
        else None
    )
    if interactive and viewer is not None:
        viewer.user_scn.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False
        viewer.user_scn.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = False
        viewer.sync()
    if viewer is not None and options.scan_source == "lidar":
        viewer.set_texts(
            (
                None,
                mujoco.mjtGridPos.mjGRID_BOTTOMLEFT.value,
                "9",
                "Lidar lines",
            )
        )
    shafts = (
        Actuated(data, "wheel_left", names[0], pause),
        Actuated(data, "wheel_right", names[1], pause),
    )
    direct = Direct(shafts, drive, deque(maxlen=1))
    node.create_subscription(Twist, "/cmd_vel", direct.accept, 1)
    joints = Measured(
        shafts,
        names,
        node.create_publisher(JointState, "/joint_states", 10),
    )
    inertial = Sampled(
        imu,
        data,
        (
            settings.number("gyro_variance", 0.001**2),
            settings.number("accelerometer_variance", 0.02**2),
        ),
        Plugged(node).imu(),
    )
    images = resources.enter_context(
        Streamed(
            data,
            queue.Queue(maxsize=1),
            color,
            depth,
            harness.picture(),
            harness.picture(
                stream="depth", reliable=fake or options.scan_source == "depth"
            ),
            (
                (lens, harness.calibration(), "camera_rgb_optical_frame"),
                (
                    projection,
                    harness.calibration(stream="depth"),
                    "camera_depth_optical_frame",
                ),
            ),
            interactive,
        ).streaming()
    )
    step = Serviced(
        Reported(
            Integrated(Physical(model, data), data, "imu_gyro", 0),
            Joined(
                (
                    Periodic(
                        data,
                        model.opt.timestep,
                        serial,
                    ),
                    Periodic(data, 0.01, Clocked(data, bridge.clock())),
                    Periodic(data, 0.01, inertial),
                    Periodic(data, 0.02, joints),
                    Periodic(
                        data,
                        1 / 50,
                        Tracked(data, "base_link", bridge.truth()),
                    ),
                    Periodic(
                        data,
                        1 / 50,
                        Contacts(
                            model,
                            data,
                            node.create_publisher(String, "/contacts", 1),
                            set(),
                        ),
                    ),
                    Periodic(data, images.period(), images),
                )
            ),
        ),
        direct,
        pause,
    )
    physics = Running(
        step,
        data,
        pause,
        direct,
    )

    frame = time.monotonic()
    refresh = frame
    beginning = frame
    while (
        node.context.ok()
        and (viewer is None or viewer.is_running())
        and (
            options.duration == 0
            or time.monotonic() - beginning < options.duration
        )
    ):
        now = time.monotonic()
        rclpy.spin_once(node, timeout_sec=0)
        serial.publish()
        while not counts.empty():
            left, right, _, _ = counts.get()
            encoders = (left, right)
            odometry = odometry.read(left, right, gyro.angle())
        clock = data.time if pause.is_set() else clock + now - frame
        previous = data.time
        physics.advance(clock)
        if data.time > previous:
            for target in targets:
                target.advance(data.time - previous)
            if targets and data.time >= update:
                robot = (
                    float(data.qpos[0]),
                    float(data.qpos[1]),
                    2 * math.atan2(data.qpos[6], data.qpos[3]),
                )
                for target in targets:
                    target.publish(data.time, robot)
                update = data.time + 0.2
        if not pause.is_set():
            if data.time >= sample:
                slipped = slip.slipping()
                slip = slip.read(
                    encoders[0], encoders[1], gyro.angle(), data.time
                )
                if slip.slipping() and not slipped:
                    log.warning(
                        "Wheels slip at %.1f s as the encoders and the gyro "
                        "disagree on the turn",
                        data.time,
                    )
                if slipped and not slip.slipping():
                    log.info("Wheels grip again at %.1f s", data.time)
                if route is not None:
                    route.mark(
                        odometry.position(),
                        (
                            data.body("base_link").xpos[0],
                            data.body("base_link").xpos[1],
                        ),
                        slipping=slip.slipping(),
                    )
                sample += 0.1
            if options.scan_source == "lidar" and data.time >= scan:
                ranges = lidar.ranges()
                if radar is not None:
                    radar.mark(ranges)
                if atlas is not None and data.time >= survey:
                    atlas.mark(
                        Placed(
                            ranges,
                            (
                                data.body("base_link").xpos[0],
                                data.body("base_link").xpos[1],
                                math.atan2(
                                    data.body("base_link").xmat[3],
                                    data.body("base_link").xmat[0],
                                ),
                            ),
                            -0.064,
                        ).points(),
                        Placed(
                            ranges,
                            (*odometry.position(), odometry.heading()),
                            -0.064,
                        ).points(),
                    )
                    survey += 1.0
                if viewer is not None:
                    with viewer.lock():
                        viewer.user_scn.ngeom = 0
                        if beams.is_set():
                            Beams(Scanned(data, "base_scan", ranges)).paint(
                                viewer.user_scn
                            )
                        Dots(Scanned(data, "base_scan", ranges)).paint(
                            viewer.user_scn
                        )

                scan += 0.2
            if camera is not None and data.time >= shot:
                camera.record(data.qpos)
                shot += 1 / 30
            if data.time >= moment:
                log.info(
                    "Encoders read %d ticks on the left and %d on the right",
                    encoders[0],
                    encoders[1],
                )
                moment += 0.5
        frame = now
        if viewer is not None and (not interactive or now >= refresh):
            viewer.sync(state_only=interactive)
            refresh = now + 1 / 30
        time.sleep(max(0.0, model.opt.timestep - (time.monotonic() - now)))

try_shutdown()
