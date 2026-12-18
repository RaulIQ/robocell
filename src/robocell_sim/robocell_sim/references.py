"""Map references associated with RTAB-Map corrections."""

from dataclasses import dataclass
from math import dist, remainder, tau
from typing import Protocol, final, override

Correction = tuple[float, float, float]
Match = tuple[int, int, Correction]
_History = tuple[Match, ...]
_TOLERANCE = 0.08


class _Comparisons(Protocol):
    """Map references available for confirming a correction."""

    def retained(self, match: Match) -> Match: ...
    def confirmed(self, match: Match) -> bool: ...


@final
@dataclass(frozen=True)
class References(_Comparisons):
    """Keep the visual reference until another visual observation arrives."""

    _history: _History

    @override
    def retained(self, match: Match) -> Match:
        """Keep the original loop closure across proximity updates."""
        if self._history and self._history[-1][0] > 0 and match[0] <= 0:
            return self._history[-1]
        return match

    @override
    def confirmed(self, match: Match) -> bool:
        """Require agreeing corrections across distinct nodes."""
        if len(self._history) != 1:
            return False
        loop, proximity, previous = self._history[-1]
        correction = match[2]
        return (
            any(
                node > 0 and node not in {loop, proximity} for node in match[:2]
            )
            and dist(correction[:2], previous[:2]) < _TOLERANCE
            and abs(remainder(correction[2] - previous[2], tau)) < _TOLERANCE
        )
