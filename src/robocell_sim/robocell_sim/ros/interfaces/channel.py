"""One calibrated channel of the RGB-D camera."""

from typing import Literal, Protocol

import mujoco

from robocell_sim.hardware.interfaces.report import Report
from robocell_sim.ros.interfaces.topic import Topic

Source = Literal["rgb", "depth"]


class Channel(Topic, Protocol):
    """Render and calibrate a single image destination."""

    def render(self, model: mujoco.MjModel) -> mujoco.Renderer:
        """Allocate a context at the image resolution."""
        ...

    def calibration(self, data: mujoco.MjData, name: Source) -> Report:
        """Bind the matching camera intrinsics to the rendering state."""
        ...
