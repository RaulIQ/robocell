"""Home action measurements for interactive and headless clients."""

from collections.abc import Callable
from dataclasses import dataclass
from typing import final, override

from robocell_sim.ros.interfaces.measurements import Measurements
from robocell_sim.ros.messages import PoseStamped


@final
@dataclass(frozen=True)
class Trace(Measurements):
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
