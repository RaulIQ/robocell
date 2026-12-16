"""MuJoCo viewer controls and the simulated laser overlay."""

from __future__ import annotations

import math
from contextlib import contextmanager
from typing import TYPE_CHECKING

import mujoco
import mujoco.viewer

from robocell_sim.display.implementations.control.toggled import Toggled
from robocell_sim.display.implementations.lidar.beams import Beams
from robocell_sim.display.implementations.lidar.dots import Dots
from robocell_sim.display.implementations.lidar.scanned import Scanned
from robocell_sim.hardware.implementations.physics.scheduled import scheduled
from robocell_sim.robot.implementations.lidar.placed import Placed

if TYPE_CHECKING:
    from argparse import Namespace
    from collections.abc import Callable, Generator
    from threading import Event

    from robocell_sim.display.implementations.windows import Windows
    from robocell_sim.display.interfaces.atlas import Atlas
    from robocell_sim.hardware.interfaces.lidar import Lidar
    from robocell_sim.robot.interfaces.odometry import Odometry


@contextmanager
def viewport(
    data: mujoco.MjData,
    options: Namespace,
    pause: Event,
    beams: Event,
) -> Generator[mujoco.viewer.Handle | None]:
    """Bind the workshop controls for the lifetime of the passive viewer."""
    if options.headless == "true":
        yield None
        return
    controls = {ord(" "): pause}
    if options.scan_source == "lidar":
        controls[ord("9")] = beams
    key = Toggled(controls)
    with mujoco.viewer.launch_passive(
        data.model, data, key_callback=key
    ) as viewer:
        if options.interactive_rgbd == "true":
            viewer.user_scn.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False
            viewer.user_scn.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = False
            viewer.sync()
        if options.scan_source == "lidar":
            viewer.set_texts(
                (
                    None,
                    mujoco.mjtGridPos.mjGRID_BOTTOMLEFT.value,
                    "9",
                    "Lidar lines",
                )
            )
        yield viewer


def _map(
    data: mujoco.MjData,
    atlas: Atlas,
    ranges: tuple[float, ...],
    odometry: Odometry,
) -> None:
    base = data.body("base_link")
    truth = (base.xpos[0], base.xpos[1], math.atan2(base.xmat[3], base.xmat[0]))
    estimate = (*odometry.position(), odometry.heading())
    atlas.mark(
        Placed(ranges, truth, -0.064).points(),
        Placed(ranges, estimate, -0.064).points(),
    )


def _paint(
    viewer: mujoco.viewer.Handle,
    scan: Scanned,
    beams: Event,
) -> None:
    with viewer.lock():
        viewer.user_scn.ngeom = 0
        if beams.is_set():
            Beams(scan).paint(viewer.user_scn)
        Dots(scan).paint(viewer.user_scn)


def scans(
    data: mujoco.MjData,
    views: Windows,
    beams: Event,
    lidar: Lidar,
) -> Callable[[mujoco.viewer.Handle | None, Odometry], None]:
    """Share each laser scan between the polar chart, maps and viewer."""
    scan = scheduled(0.2)
    survey = scheduled(1.0)

    def draw(viewer: mujoco.viewer.Handle | None, odometry: Odometry) -> None:
        if not scan(data.time):
            return
        ranges = lidar.ranges()
        if views.radar is not None:
            views.radar.mark(ranges)
        if views.atlas is not None and survey(data.time):
            _map(data, views.atlas, ranges, odometry)
        if viewer is not None:
            _paint(viewer, Scanned(data, "base_scan", ranges), beams)

    return draw
