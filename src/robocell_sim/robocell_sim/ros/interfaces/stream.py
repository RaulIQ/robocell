"""Camera operations needed by the simulation owner."""

from typing import Protocol, Self

from robocell_sim.hardware.interfaces.report import Report
from robocell_sim.ros.interfaces.lifetime import Lifetime


class Stream(Report, Protocol):
    """A stream bound to the rendering thread's lifetime."""

    def period(self) -> float:
        """Return the simulation interval between captures."""
        ...

    def streaming(self, *, timeout: float = 5.0) -> Lifetime[Self]:
        """Monitor rendering until the simulation releases the stream."""
        ...

    def show(self) -> None:
        """Render snapshots on the camera thread."""
        ...
