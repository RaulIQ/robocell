"""Home action measurements for interactive and headless clients."""

from collections.abc import Callable
from dataclasses import dataclass
from typing import Protocol, final, override

from robocell_sim.ros.messages import PoseStamped


class _Measurements(Protocol):
    """Observe the lifecycle of the Home action."""

    def sent(self, pose: PoseStamped) -> None: ...
    def completed(self, status: int) -> None: ...
    def rejected(self) -> None: ...


@final
@dataclass(frozen=True)
class Trace(_Measurements):
    """Optional measurements of the Home action for experiments."""

    _sent: tuple[Callable[[PoseStamped], None], ...] = ()
    _completed: tuple[Callable[[int], None], ...] = ()
    _rejected: tuple[Callable[[], None], ...] = ()

    @override
    def sent(self, pose: PoseStamped) -> None:
        """Record the submitted destination."""
        for observer in self._sent:
            observer(pose)

    @override
    def completed(self, status: int) -> None:
        """Record the terminal action status."""
        for observer in self._completed:
            observer(status)

    @override
    def rejected(self) -> None:
        """Record a refusal to start Home."""
        for observer in self._rejected:
            observer()
