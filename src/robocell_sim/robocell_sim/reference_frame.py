"""Reference timestamps accepted by RTAB-Map."""

from dataclasses import dataclass
from typing import Protocol, final, override

from robocell_sim.references import Correction

Candidate = tuple[int, int, tuple[int, int], Correction | tuple[()]]


class _Observation(Protocol):
    """A frame that may have localized the robot."""

    def accepted(self, previous: int) -> bool: ...
    def candidate(
        self, now: int, correction: Correction | tuple[()]
    ) -> Candidate: ...


@final
@dataclass(frozen=True)
class ReferenceFrame(_Observation):
    """Loop closure and proximity references associated with one capture."""

    _stamp: int
    _reference: tuple[int, int]

    @override
    def accepted(self, previous: int) -> bool:
        """Count a new RTAB-Map observation once."""
        return self._stamp > previous and any(
            node > 0 for node in self._reference
        )

    @override
    def candidate(
        self, now: int, correction: Correction | tuple[()]
    ) -> Candidate:
        """Allow the map transform to settle before confirming it."""
        return self._stamp, now + 150_000_000, self._reference, correction
