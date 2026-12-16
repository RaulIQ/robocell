"""ROS sensor streams assembled from the simulation and its settings."""

import logging
import math
import queue
import secrets

import mujoco
import numpy as np

from robocell_sim.hardware.implementations.camera.pinhole import Pinhole
from robocell_sim.hardware.implementations.imu.gaussian import Gaussian
from robocell_sim.hardware.implementations.imu.noisy import Noisy
from robocell_sim.hardware.implementations.imu.sensed import Sensed
from robocell_sim.hardware.interfaces.report import Report
from robocell_sim.ros.implementations.camera.streamed import Streamed
from robocell_sim.ros.implementations.imu.sampled import Sampled
from robocell_sim.ros.interfaces.harness import Harness
from robocell_sim.ros.interfaces.settings import Settings
from robocell_sim.ros.interfaces.topic import Topic


def inertial(data: mujoco.MjData, settings: Settings, topic: Topic) -> Report:
    """Build the seeded IMU and its covariance report."""
    seed = settings.whole("seed", -1)
    if seed < 0:
        seed = secrets.randbits(31)
    generator = np.random.default_rng(seed)
    x, y, z = generator.normal(0.0, settings.number("gyro_bias", 0.0075), 3)
    logging.getLogger("robocell").info(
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
    return Sampled(
        imu,
        data,
        (
            settings.number("gyro_variance", 0.001**2),
            settings.number("accelerometer_variance", 0.02**2),
        ),
        topic,
    )


def camera(
    data: mujoco.MjData,
    harness: Harness,
    color: tuple[int, int],
    *,
    reliable: bool,
    interactive: bool,
) -> Streamed:
    """Calibrate both streams at their actual publication resolutions."""
    model = data.model
    columns, rows = model.cam_resolution[model.camera("camera_depth").id]
    depth = (int(columns), int(rows))
    lens = Pinhole(
        math.radians(model.cam_fovy[model.camera("camera_rgb").id]), *color
    )
    projection = Pinhole(
        math.radians(model.cam_fovy[model.camera("camera_depth").id]), *depth
    )
    logging.getLogger("robocell").info(
        "Camera sees through the intrinsics %s", lens.matrix()
    )
    return Streamed(
        data,
        queue.Queue(maxsize=1),
        color,
        depth,
        harness.picture(),
        harness.picture(stream="depth", reliable=reliable),
        (
            (lens, harness.calibration(), "camera_rgb_optical_frame"),
            (
                projection,
                harness.calibration(stream="depth"),
                "camera_depth_optical_frame",
            ),
        ),
        interactive,
    )
