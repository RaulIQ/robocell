"""Diagnostic readings and optional previews on the simulator clock."""

from __future__ import annotations

import logging
from typing import TYPE_CHECKING

from robocell_sim.hardware.implementations.physics.scheduled import scheduled

if TYPE_CHECKING:
    from collections.abc import Callable

    import mujoco

    from robocell_sim.display.implementations.windows import Windows
    from robocell_sim.hardware.interfaces.gyro import Gyro
    from robocell_sim.robot.interfaces.odometry import Odometry
    from robocell_sim.robot.interfaces.slip import Slip


def diagnostics(
    data: mujoco.MjData, views: Windows, gyro: Gyro, slip: Slip
) -> Callable[[tuple[int, int], Odometry], None]:
    """Sample slip, preview the route and camera, and report encoder totals."""
    track = _track(data, views, gyro, slip)
    shot = scheduled(1 / 30)
    moment = scheduled(0.5)

    def report(encoders: tuple[int, int], odometry: Odometry) -> None:
        track(encoders, odometry)
        if views.camera is not None and shot(data.time):
            views.camera.record(data.qpos)
        if moment(data.time):
            logging.getLogger("robocell").info(
                "Encoders read %d ticks on the left and %d on the right",
                *encoders,
            )

    return report


def _track(
    data: mujoco.MjData, views: Windows, gyro: Gyro, slip: Slip
) -> Callable[[tuple[int, int], Odometry], None]:
    sample = scheduled(0.1)

    def mark(encoders: tuple[int, int], odometry: Odometry) -> None:
        nonlocal slip
        if sample(data.time):
            previous = slip
            slip = slip.read(*encoders, gyro.angle(), data.time)
            _transition(previous, slip, data.time)
            if views.route is not None:
                position = data.body("base_link").xpos
                views.route.mark(
                    odometry.position(),
                    (position[0], position[1]),
                    slipping=slip.slipping(),
                )

    return mark


def _transition(previous: Slip, current: Slip, moment: float) -> None:
    log = logging.getLogger("robocell")
    if current.slipping() and not previous.slipping():
        log.warning(
            "Wheels slip at %.1f s as the encoders and the gyro "
            "disagree on the turn",
            moment,
        )
    if previous.slipping() and not current.slipping():
        log.info("Wheels grip again at %.1f s", moment)
