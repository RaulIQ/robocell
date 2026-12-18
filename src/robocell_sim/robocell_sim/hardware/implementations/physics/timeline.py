"""The simulated time consumed by each frame."""

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import TYPE_CHECKING, final

if TYPE_CHECKING:
    from threading import Event

    import mujoco

    from robocell_sim.hardware.interfaces.physics import Physics


@final
@dataclass(frozen=True)
class Timeline:
    """Physics clock with partially consumed wall time."""

    _data: mujoco.MjData
    _pause: Event
    _physics: Physics
    _clock: float

    def __call__(self, elapsed: float) -> tuple[Timeline, float]:
        """Carry unfinished work forward and discard time while paused."""
        previous = self._data.time
        clock = previous if self._pause.is_set() else self._clock + elapsed
        self._physics.advance(clock)
        return replace(self, _clock=clock), self._data.time - previous
