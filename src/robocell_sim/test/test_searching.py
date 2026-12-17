"""Approach planning from a recorded track."""

import runpy
import sys
from dataclasses import dataclass
from typing import Self, final, override

import pytest
import rclpy
from hamcrest import assert_that, equal_to
from robocell_sim.robot.interfaces.searching import (
    Decision,
    History,
    Point,
    Searching,
    Track,
)


@final
@dataclass(frozen=True)
class Recorded(Searching):
    """Replay the same observations throughout planning."""

    _history: History

    @override
    def remember(self, stamp: int, point: Point) -> Self:
        return self

    @override
    def reject(self, stamp: int, point: Point) -> Self:
        return self

    @override
    def advance(self, now: int, *, mapped: bool) -> tuple[Self, Decision]:
        return self, "follow"

    @override
    def stop(self) -> Self:
        return self

    @override
    def track(self) -> Track:
        return self._history, (), ()


def test_the_approach_leaves_room_for_the_recorded_motion(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Use a search with no concrete history or trail attributes."""
    session: Searching = Recorded(
        ((2_380_000_000, (0.27, 1.94)), (3_600_000_000, (0.27, 1.76)))
    )
    monkeypatch.setattr(
        "robocell_sim.robot.implementations.following.search.Search",
        lambda _: session,
    )
    monkeypatch.setattr(sys, "argv", ["approached.py"])
    monkeypatch.setattr(rclpy, "spin", lambda _: None)
    approach = runpy.run_module("robocell_sim.approached")["approach"]
    assert_that(
        approach((0.27, 1.76), (0.27, 0.62)),
        equal_to((0.27, 0.62)),
        "The robot did not leave room for the incoming target",
    )
