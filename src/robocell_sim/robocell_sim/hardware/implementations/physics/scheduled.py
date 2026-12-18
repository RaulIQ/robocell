"""Deadlines checked once per display frame."""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, final

if TYPE_CHECKING:
    from collections.abc import Iterator

    import mujoco


@final
@dataclass(frozen=True)
class Scheduled:
    """Periodic samples starting at simulation time zero."""

    _data: mujoco.MjData
    _period: float

    def __iter__(self) -> Iterator[bool]:
        """Consume at most one overdue sample on each frame."""
        deadline = 0.0
        while True:
            due = self._data.time >= deadline
            if due:
                deadline += self._period
            yield due
