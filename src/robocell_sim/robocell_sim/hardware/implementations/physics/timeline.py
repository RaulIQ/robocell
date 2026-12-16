"""Wall-clock pacing and the simulated time consumed by each frame."""

from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from collections.abc import Callable, Iterator
    from threading import Event

    import mujoco

    from robocell_sim.hardware.interfaces.physics import Physics


def frames(
    period: float,
    duration: float,
    now: Callable[[], float],
    wait: Callable[[float], None],
) -> Iterator[tuple[float, float]]:
    """Yield frame starts and wall intervals until the run expires."""
    previous = beginning = now()
    while True:
        current = now()
        if duration and current - beginning >= duration:
            return
        yield current, current - previous
        previous = current
        wait(max(0.0, period - (now() - current)))


def timeline(
    data: mujoco.MjData,
    pause: Event,
    physics: Physics,
) -> Callable[[float], float]:
    """Carry unfinished work forward and discard elapsed time while paused."""
    clock = data.time

    def advance(elapsed: float) -> float:
        nonlocal clock
        previous = data.time
        clock = previous if pause.is_set() else clock + elapsed
        physics.advance(clock)
        return data.time - previous

    return advance
