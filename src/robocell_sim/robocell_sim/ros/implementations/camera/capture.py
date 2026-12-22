"""Rendering and publication of a synchronized pair of images."""

from contextlib import ExitStack, closing
from dataclasses import dataclass
from typing import final

import mujoco

from robocell_sim.hardware.implementations.camera.paired import Paired
from robocell_sim.hardware.implementations.camera.rendered import Rendered
from robocell_sim.hardware.interfaces.report import Report
from robocell_sim.ros.implementations.camera.filmed import Filmed
from robocell_sim.ros.interfaces.channel import Channel


@final
@dataclass(frozen=True, kw_only=True)
class Capture:
    """Bind both images to a single scene on the rendering thread."""

    _color: Channel
    _depth: Channel

    def __call__(
        self, data: mujoco.MjData, resources: ExitStack, *, interactive: bool
    ) -> tuple[Report, ...]:
        """Open both renderers and prepare their synchronized reports."""
        color = resources.enter_context(closing(self._color.render(data.model)))
        depth = resources.enter_context(closing(self._depth.render(data.model)))
        if interactive:
            for context in (color, depth):
                context.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False
                context.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = False
        return (
            Filmed(
                data,
                Paired(Rendered(color, data, "camera_rgb"), depth, data),
                self._color,
                self._depth,
            ),
            self._color.calibration(data, "rgb"),
            self._depth.calibration(data, "depth"),
        )
