"""Inputs shared by Follow and Home on one navigation event loop."""

from collections.abc import Callable
from dataclasses import dataclass, field
from typing import final

from robocell_sim.ros.implementations.command.trace import Trace
from robocell_sim.ros.interfaces.follow_request import Dispatch


@final
@dataclass(frozen=True)
class Controls:
    """Manual stop, event delivery and optional measurements."""

    stop: Callable[[], None]
    dispatch: Dispatch
    trace: Trace = field(default_factory=Trace)
