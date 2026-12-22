"""A single ROS camera feed."""

import logging
from dataclasses import dataclass
from math import radians
from typing import final, override

import mujoco

from robocell_sim.hardware.implementations.camera.pinhole import Pinhole
from robocell_sim.hardware.interfaces.report import Report
from robocell_sim.ros.implementations.camera.calibrated import Calibrated
from robocell_sim.ros.interfaces.channel import Channel, Source
from robocell_sim.ros.interfaces.topic import Topic


@final
@dataclass(frozen=True, kw_only=True)
class Feed(Channel):
    """One optical frame at its own resolution and ROS destinations."""

    _size: tuple[int, int]
    _image: Topic
    _info: Topic

    @override
    def render(self, model: mujoco.MjModel) -> mujoco.Renderer:
        """Open this channel's context on the rendering thread."""
        width, height = self._size
        return mujoco.Renderer(model, height, width)

    @override
    def calibration(self, data: mujoco.MjData, name: Source) -> Report:
        """Project the model's field of view onto the rendered image."""
        camera = data.model.camera(f"camera_{name}")
        lens = Pinhole(radians(data.model.cam_fovy[camera.id]), *self._size)
        if name == "rgb":
            logging.getLogger("robocell").info(
                "Camera sees through the intrinsics %s", lens.matrix()
            )
        return Calibrated(
            data,
            lens,
            self._size,
            (self._info, f"camera_{name}_optical_frame"),
        )

    @override
    def publish(self, message: object, /) -> None:
        """Send pixels to this channel's image topic."""
        self._image.publish(message)
