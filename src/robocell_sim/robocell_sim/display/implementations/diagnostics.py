"""Diagnostic readings and optional previews on the simulator clock."""

from __future__ import annotations

import logging
from dataclasses import dataclass
from typing import TYPE_CHECKING, final

from robocell_sim.hardware.implementations.physics.scheduled import Scheduled

if TYPE_CHECKING:
    from collections.abc import Iterator

    import mujoco

    from robocell_sim.display.implementations.windows import Views
    from robocell_sim.display.interfaces.route import Route
    from robocell_sim.display.interfaces.video import Video
    from robocell_sim.hardware.interfaces.gyro import Gyro
    from robocell_sim.robot.interfaces.odometry import Odometry
    from robocell_sim.robot.interfaces.slip import Slip


@final
@dataclass(frozen=True)
class _Transition:
    """Changes in measured wheel grip."""

    _previous: Slip
    _current: Slip

    def __call__(self, moment: float) -> None:
        """Report when the wheels lose or regain grip."""
        log = logging.getLogger("robocell")
        if self._current.slipping() and not self._previous.slipping():
            log.warning(
                "Wheels slip at %.1f s as the encoders and the gyro "
                "disagree on the turn",
                moment,
            )
        if self._previous.slipping() and not self._current.slipping():
            log.info("Wheels grip again at %.1f s", moment)


@final
@dataclass(frozen=True)
class Diagnostics:
    """Preview the route and camera and report wheel grip and encoder totals."""

    _data: mujoco.MjData
    _views: Views
    _gyro: Gyro
    _slip: Slip

    def __call__(
        self, readings: Iterator[tuple[tuple[int, int], Odometry]]
    ) -> None:
        """Sample the latest wheel readings on each requested frame."""
        slip = self._slip
        samples = iter(Scheduled(self._data, 0.1))
        preview = _Preview(
            self._data,
            self._views[1],
            iter(Scheduled(self._data, 1 / 30)),
            iter(Scheduled(self._data, 0.5)),
        )
        for encoders, odometry in readings:
            if next(samples):
                slip = _Track(self._data, self._gyro, slip)(
                    encoders, odometry, self._views[0]
                )
            preview(encoders)


@final
@dataclass(frozen=True)
class _Track:
    """Compare encoder motion with the gyroscope and the actual trajectory."""

    _data: mujoco.MjData
    _gyro: Gyro
    _slip: Slip

    def __call__(
        self,
        encoders: tuple[int, int],
        odometry: Odometry,
        routes: tuple[Route, ...],
    ) -> Slip:
        """Mark the route with the current grip estimate."""
        slip = self._slip.read(*encoders, self._gyro.angle(), self._data.time)
        _Transition(self._slip, slip)(self._data.time)
        for route in routes:
            position = self._data.body("base_link").xpos
            route.mark(
                odometry.position(),
                (position[0], position[1]),
                slipping=slip.slipping(),
            )
        return slip


@final
@dataclass(frozen=True)
class _Preview:
    """Independent camera and encoder display rates."""

    _data: mujoco.MjData
    _cameras: tuple[Video, ...]
    _shots: Iterator[bool]
    _moments: Iterator[bool]

    def __call__(self, encoders: tuple[int, int]) -> None:
        """Send new frames and report wheel ticks at their own rates."""
        if next(self._shots):
            for camera in self._cameras:
                camera.record(self._data.qpos)
        if next(self._moments):
            logging.getLogger("robocell").info(
                "Encoders read %d ticks on the left and %d on the right",
                *encoders,
            )
