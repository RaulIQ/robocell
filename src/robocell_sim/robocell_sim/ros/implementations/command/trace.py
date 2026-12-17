"""Home action measurements for interactive and headless clients."""

from collections.abc import Callable
from dataclasses import dataclass
from typing import final

from robocell_sim.ros.messages import PoseStamped


@final
@dataclass(frozen=True)
class Trace:
    """Optional measurements of the Home action for experiments."""

    sent: Callable[[PoseStamped], None] = lambda _: None
    completed: Callable[[int], None] = lambda _: None
    rejected: Callable[[], None] = lambda: None
