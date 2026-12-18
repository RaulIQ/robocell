"""Navigation decisions and their last reported outcomes."""

from dataclasses import dataclass
from typing import Protocol, final, override

from robocell_sim.robot.interfaces.pursuing import Progress
from robocell_sim.robot.interfaces.returning import Returning


class _Status(Protocol):
    """Combine the two owners of autonomous motion."""

    def follow(self) -> tuple[Progress, str]: ...
    def returning(self) -> tuple[Returning, str]: ...
    def released(self) -> bool: ...


@final
@dataclass(frozen=True)
class Status(_Status):
    """Navigation decisions and their last reported outcomes."""

    _pursuit: Progress
    _target: str
    _home: Returning
    _trip: str

    @override
    def follow(self) -> tuple[Progress, str]:
        """Report Follow ownership with its most recent event."""
        return self._pursuit, self._target

    @override
    def returning(self) -> tuple[Returning, str]:
        """Report Home ownership with its most recent event."""
        return self._home, self._trip

    @override
    def released(self) -> bool:
        """Check whether all autonomous goals have ended."""
        return not self._home.busy() and self._pursuit.released()
