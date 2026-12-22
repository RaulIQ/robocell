"""ROS sensor streams assembled from the simulation and its settings."""

import logging
import queue
import secrets
from dataclasses import dataclass
from typing import Protocol, final, override

import mujoco
import numpy as np

from robocell_sim.hardware.implementations.imu.gaussian import Gaussian
from robocell_sim.hardware.implementations.imu.noisy import Noisy
from robocell_sim.hardware.implementations.imu.sensed import Sensed
from robocell_sim.hardware.interfaces.report import Report
from robocell_sim.ros.implementations.camera.capture import Capture
from robocell_sim.ros.implementations.camera.feed import Feed
from robocell_sim.ros.implementations.camera.streamed import Streamed
from robocell_sim.ros.implementations.imu.sampled import Sampled
from robocell_sim.ros.interfaces.harness import Harness
from robocell_sim.ros.interfaces.settings import Settings
from robocell_sim.ros.interfaces.stream import Stream
from robocell_sim.ros.interfaces.topic import Topic


class _Sensors(Protocol):
    """Sensor publishers configured for a shared simulation."""

    def inertial(self, settings: Settings, topic: Topic) -> Report:
        """Attach noisy inertial measurements."""
        ...

    def camera(
        self, harness: Harness, color: tuple[int, int], *, interactive: bool
    ) -> Stream:
        """Attach the RGB-D streams."""
        ...


@final
@dataclass(frozen=True)
class Sensors(_Sensors):
    """Calibrated sensor streams for a MuJoCo simulation."""

    _data: mujoco.MjData

    @override
    def inertial(self, settings: Settings, topic: Topic) -> Report:
        """Build the seeded IMU and its covariance report."""
        seed = settings.whole("seed", -1)
        if seed < 0:
            seed = secrets.randbits(31)
        generator = np.random.default_rng(seed)
        x, y, z = generator.normal(0.0, settings.number("gyro_bias", 0.0075), 3)
        logging.getLogger("robocell").info(
            "IMU gyro bias is %.5f, %.5f and %.5f rad/s about "
            "x, y and z with the seed %d",
            x,
            y,
            z,
            seed,
        )
        imu = Noisy(
            Sensed(self._data, "imu_gyro", "imu_accelerometer"),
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
            self._data,
            (
                settings.number("gyro_variance", 0.001**2),
                settings.number("accelerometer_variance", 0.02**2),
            ),
            topic,
        )

    @override
    def camera(
        self,
        harness: Harness,
        color: tuple[int, int],
        *,
        interactive: bool,
    ) -> Stream:
        """Calibrate both streams at their actual publication resolutions."""
        model = self._data.model
        columns, rows = model.cam_resolution[model.camera("camera_depth").id]
        return Streamed(
            self._data,
            queue.Queue(maxsize=1),
            Capture(
                _color=Feed(
                    _size=color,
                    _image=harness.picture(),
                    _info=harness.calibration(),
                ),
                _depth=Feed(
                    _size=(int(columns), int(rows)),
                    _image=harness.picture(stream="depth", reliable=True),
                    _info=harness.calibration(stream="depth"),
                ),
            ),
            _interactive=interactive,
        )
