"""Deadlines checked once per display frame."""

from collections.abc import Callable


def scheduled(period: float) -> Callable[[float], bool]:
    """Consume one deadline per check, starting at simulation time zero."""
    deadline = 0.0

    def due(moment: float) -> bool:
        nonlocal deadline
        if moment < deadline:
            return False
        deadline += period
        return True

    return due
