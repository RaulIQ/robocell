"""Wall-clock pacing for the simulation."""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, final

if TYPE_CHECKING:
    from collections.abc import Callable, Iterator


@final
@dataclass(frozen=True)
class Frames:
    """Frame starts and wall intervals until the run expires."""

    _period: float
    _duration: float
    _now: Callable[[], float]
    _wait: Callable[[float], None]

    def __iter__(self) -> Iterator[tuple[float, float]]:
        """Sleep only for the unused part of each frame."""
        previous = beginning = self._now()
        while True:
            current = self._now()
            if self._duration and current - beginning >= self._duration:
                return
            yield current, current - previous
            previous = current
            self._wait(max(0.0, self._period - (self._now() - current)))
