"""Tests for publishing motor progress only on a valid simulation clock."""

import logging
from dataclasses import dataclass
from typing import final, override

from hamcrest import assert_that, equal_to
from robocell_sim.robot.interfaces.pilot import Joints, Pilot
from robocell_sim.ros.implementations.motor.progressed import Progressed

from test.kept import Kept


@final
@dataclass(frozen=True)
class _Pilot(Pilot):
    """Count attempts to advance before the first clock message."""

    _calls: list[int]

    @override
    def advance(
        self, moment: float, clock: int
    ) -> tuple[str, tuple[Joints, ...]]:
        self._calls.append(int(moment) + clock)
        return "", ()

    @override
    def command(self, velocity: tuple[float, float], moment: float) -> None:
        self._calls.append(len(velocity) + int(moment))

    @override
    def retry(self, moment: float, *, recovery: bool) -> None:
        self._calls.append(int(moment) + int(recovery))

    @override
    def close(self) -> None:
        self._calls.append(-1)


def test_progressed_waits_for_the_first_simulation_clock() -> None:
    """A missing clock cannot invalidate a fresh drive session."""
    calls: list[int] = []
    Progressed(
        ("left", "right"),
        (Kept([]), Kept([])),
        logging.getLogger("test"),
        [("", -1)],
    )(_Pilot(calls), 1.0, -1)
    assert_that(
        calls,
        equal_to([]),
        "the motor pilot did not wait for the first simulation clock",
    )
