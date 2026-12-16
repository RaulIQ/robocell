#!/usr/bin/env python3
"""Entry point of robocell."""

import logging
import math
import multiprocessing
import queue
import threading
import time
from argparse import ArgumentParser, Namespace
from collections import deque
from contextlib import ExitStack, suppress
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist  # type: ignore[import-untyped]  # Jazzy ships this module without typing information
from rclpy.executors import ExternalShutdownException
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Header, String  # type: ignore[import-untyped]  # ROS generates message modules without types
from tf2_ros import Buffer, TransformListener  # type: ignore[import-untyped]  # Jazzy ships this module without typing information

from robocell_sim.display.implementations.viewport import scans, viewport
from robocell_sim.display.implementations.windows import windows
from robocell_sim.hardware.implementations.imu.accumulated import Accumulated
from robocell_sim.hardware.implementations.imu.integrated import Integrated
from robocell_sim.hardware.implementations.lidar.raycast import Raycast
from robocell_sim.hardware.implementations.lidar.serial import (
    serial as connection,
)
from robocell_sim.hardware.implementations.motor.actuated import Actuated
from robocell_sim.hardware.implementations.physics.joined import Joined
from robocell_sim.hardware.implementations.physics.periodic import Periodic
from robocell_sim.hardware.implementations.physics.physical import Physical
from robocell_sim.hardware.implementations.physics.reported import Reported
from robocell_sim.hardware.implementations.physics.running import Running
from robocell_sim.hardware.implementations.physics.scene import scene
from robocell_sim.hardware.implementations.physics.scheduled import scheduled
from robocell_sim.hardware.implementations.physics.serviced import Serviced
from robocell_sim.hardware.implementations.physics.timeline import (
    frames,
    timeline,
)
from robocell_sim.hardware.interfaces.report import Report
from robocell_sim.robot.implementations.drive.differential import Differential
from robocell_sim.robot.implementations.drive.limited import Limited
from robocell_sim.robot.implementations.odometry.compared import Compared
from robocell_sim.robot.implementations.odometry.gyroscopic import Gyroscopic
from robocell_sim.robot.interfaces.odometry import Odometry
from robocell_sim.robot.interfaces.slip import Slip
from robocell_sim.ros.implementations.clock.clocked import Clocked
from robocell_sim.ros.implementations.clock.frozen import Frozen, SetBool
from robocell_sim.ros.implementations.clock.session import session
from robocell_sim.ros.implementations.motor.direct import Direct
from robocell_sim.ros.implementations.motor.measured import Measured
from robocell_sim.ros.implementations.physics.contacts import Contacts
from robocell_sim.ros.implementations.pose.tracked import Tracked
from robocell_sim.ros.implementations.settings.declared import Declared
from robocell_sim.ros.implementations.wiring.advertised import Advertised
from robocell_sim.ros.implementations.wiring.geared import Geared
from robocell_sim.ros.implementations.wiring.plugged import Plugged
from robocell_sim.ros.implementations.wiring.sensors import camera, inertial
from robocell_sim.ros.implementations.wiring.targets import (
    motion,
    pose,
    targets,
)
from robocell_sim.ros.implementations.wiring.wired import Wired

_MIN_RANGE = 0.15
_MAX_RANGE = 12.0


def parse() -> Namespace:
    """Validate simulator options after removing ROS arguments."""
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
    arguments.add_argument("--lidar-range-max", type=float, default=_MAX_RANGE)
    arguments.add_argument(
        "--scan-source", choices=("depth", "lidar"), default="depth"
    )
    arguments.add_argument("--robot-yaw", type=float, default=math.pi / 2)
    arguments.add_argument(
        "--rgb-decimation", type=int, choices=(1, 2), default=1
    )
    options = arguments.parse_args(remove_ros_args()[1:])
    if not math.isfinite(options.duration) or options.duration < 0:
        arguments.error("Duration must be finite and nonnegative")
    if not math.isfinite(options.robot_yaw):
        arguments.error("Robot yaw must be finite")
    if (
        options.scan_source == "lidar"
        and not _MIN_RANGE < options.lidar_range_max <= _MAX_RANGE
    ):
        arguments.error(
            "Maximum lidar range must be above 0.15 m and at most 12 m"
        )
    return options


def main() -> None:
    """Compose the workshop and run it until the operator stops it."""
    options = parse()
    model, data = scene(
        Path(get_package_share_directory("robocell_sim")) / "models/waffle_pi",
        options.robot_yaw,
        corridor=options.corridor == "true",
        corner=options.corner == "true",
        landmarks=options.landmarks == "true",
    )
    pause = threading.Event()
    beams = threading.Event()
    drive = Limited(Differential(0.033, 0.288), 7.88)
    encoders = (0, 0)
    gyro = Accumulated(data, 0)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s")
    log = logging.getLogger("robocell")
    odometry: Odometry = Gyroscopic(
        drive,
        4096,
        pose(data),
        (0, 0, 0.0),
    )
    slip: Slip = Compared(
        drive, 4096, 0.3, ((0, 0, 0.0, 0.0), (0, 0, 0.0, 0.0))
    )
    width, height = model.cam_resolution[model.camera("camera_rgb").id]
    interactive = options.interactive_rgbd == "true"
    color = (
        int(width) // options.rgb_decimation,
        int(height) // options.rgb_decimation,
    )
    sample = scheduled(0.1)
    shot = scheduled(1 / 30)
    moment = scheduled(0.5)
    with (
        suppress(KeyboardInterrupt, ExternalShutdownException),
        windows(
            options, model, color, multiprocessing.get_context("fork")
        ) as views,
        session() as running,
        ExitStack() as resources,
    ):
        node = rclpy.create_node("sim")
        bridge = Advertised(node)
        harness = Wired(node)
        settings = Declared(node)
        buffer = Buffer(node=node)
        listener = TransformListener(buffer, node)
        resources.callback(listener.unregister)
        fake = settings.flag("fake_target", default=False)
        move = motion(data, targets(node, data, buffer, fake=fake))
        counts: queue.SimpleQueue[tuple[int, int, float, Header]] = (
            queue.SimpleQueue()
        )
        names = ("wheel_left_joint", "wheel_right_joint")
        Geared(node, names, 4096, "odom").count(counts)
        node.create_service(SetBool, "~/pause", Frozen(pause))
        imu = inertial(data, settings, Plugged(node).imu())
        serial = None
        draw = None
        laser: tuple[Report, ...] = ()
        if options.scan_source == "lidar":
            reach = (_MIN_RANGE, options.lidar_range_max)
            port = settings.text(
                "lidar_port", str(Path.home() / ".ros" / "robocell-lidar")
            )
            serial = resources.enter_context(
                connection(Path(port), data, reach)
            )
            laser = (Periodic(data, model.opt.timestep, serial),)
            draw = scans(
                data, views, beams, Raycast(model, data, "base_scan", reach)
            )
        viewer = resources.enter_context(viewport(data, options, pause, beams))
        shafts = (
            Actuated(data, "wheel_left", names[0], pause),
            Actuated(data, "wheel_right", names[1], pause),
        )
        direct = Direct(shafts, drive, deque(maxlen=1))
        node.create_subscription(Twist, "/cmd_vel", direct.accept, 1)
        joints = Measured(shafts, names, harness.joints())
        images = resources.enter_context(
            camera(
                data,
                harness,
                color,
                reliable=fake or options.scan_source == "depth",
                interactive=interactive,
            ).streaming()
        )
        step = Serviced(
            Reported(
                Integrated(Physical(model, data), data, "imu_gyro", 0),
                Joined(
                    (
                        *laser,
                        Periodic(data, 0.01, Clocked(data, bridge.clock())),
                        Periodic(data, 0.01, imu),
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
        advance = timeline(data, pause, Running(step, data, pause, direct))
        refresh = 0.0
        for now, elapsed in frames(
            model.opt.timestep, options.duration, time.monotonic, time.sleep
        ):
            if (
                not running()
                or not node.context.ok()
                or (viewer is not None and not viewer.is_running())
            ):
                break
            rclpy.spin_once(node, timeout_sec=0)
            if serial is not None:
                serial.publish()
            while not counts.empty():
                left, right, _, _ = counts.get()
                encoders = (left, right)
                odometry = odometry.read(left, right, gyro.angle())
            move(advance(elapsed))
            if not pause.is_set():
                if sample(data.time):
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
                    if views.route is not None:
                        views.route.mark(
                            odometry.position(),
                            (
                                data.body("base_link").xpos[0],
                                data.body("base_link").xpos[1],
                            ),
                            slipping=slip.slipping(),
                        )
                if draw is not None:
                    draw(viewer, odometry)
                if views.camera is not None and shot(data.time):
                    views.camera.record(data.qpos)
                if moment(data.time):
                    log.info(
                        "Encoders read %d ticks on the left and %d on the right",
                        encoders[0],
                        encoders[1],
                    )
            if viewer is not None and (not interactive or now >= refresh):
                viewer.sync(state_only=interactive)
                refresh = now + 1 / 30


if __name__ == "__main__":
    main()
