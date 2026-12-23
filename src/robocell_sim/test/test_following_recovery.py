"""Camera orientation on the known side of an opening."""

from dataclasses import dataclass
from math import atan2, pi
from typing import final, override

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.floor import Floor
from robocell_sim.robot.implementations.following.lookout import Lookout
from robocell_sim.robot.implementations.following.recovery import Recovery
from robocell_sim.robot.interfaces.passages import Region
from robocell_sim.robot.interfaces.recovering import (
    Decision,
    Loss,
    Plan,
    Plans,
    Snapshot,
    Ticket,
)
from robocell_sim.robot.interfaces.searching import Point, Track


@final
@dataclass(frozen=True)
class _Idle(Plans):
    """Forbid a speculative target path during observation."""

    _reason: str

    @override
    def request(
        self,
        ticket: Ticket,
        area: Region,
        ends: tuple[Point, Point],
        deadline: int,
    ) -> None:
        raise AssertionError(self._reason)

    @override
    def result(self, ticket: Ticket, now: int) -> Plan:
        raise AssertionError(self._reason)

    @override
    def cancel(self) -> None:
        pass

    @override
    def released(self) -> bool:
        return True


def snapshot(wall: int) -> Snapshot:
    """Place a wall ending at a visible frontier."""
    cells = [-1] * (65 * 41)
    for y in range(13, 24):
        cells[65 * y : 65 * y + 64] = [0] * 64
    cells[65 * 24 : 65 * 24 + wall] = [100] * wall
    area = Lookout(Floor(cells, 65), 0.05, (33, 18)).reached()
    return (
        (
            (cells, 65, 0.05, (0.0, 0.0)),
            (
                lambda p: (p[1], -p[0]),
                -pi / 2,
                lambda p: (round(20 * p[0]), round(20 * p[1])),
                (1.7, 1.5),
            ),
            ("observation", ((2.45, 0.95),), area),
        ),
        (1.65, 0.90),
        lambda p: (p[0] - 1.65, p[1] - 0.9),
    )


def inspect(wall: int) -> tuple[Loss, Decision]:
    """Place the sparse trail opposite to the current direction."""
    state: Loss = (
        (b"F" * 16, 1_100_000_000, 17_100_000_000),
        "active",
        (0, (), (), ((), "new")),
        (0, (), ()),
    )
    track: Track = (
        (
            (0, (-1.5, 1.75)),
            (600_000_000, (-1.5, 1.45)),
            (900_000_000, (-1.5, 1.60)),
            (1_100_000_000, (-1.5, 1.70)),
        ),
        ((-1.5, 1.75), (-1.5, 1.45)),
        (),
    )
    return Recovery(state).update(
        _Idle("An observation did not bypass NavFn"),
        track,
        snapshot(wall),
        (10_400_000_000, 0.53),
    )


@pytest.mark.parametrize(
    ("wall", "angle"), [(50, atan2(4, 7)), (0, atan2(1.5 - 0.95, 1.7 - 2.45))]
)
def test_an_observation_faces_the_visible_opening_or_sighting(
    wall: int, angle: float
) -> None:
    """Use a visible edge when a wall blocks the direct camera ray."""
    state, decision = inspect(wall)
    assert_that(
        (state[0][2], decision[2]),
        equal_to((17_100_000_000, ((2.45, 0.95), angle))),
        "The observation did not face the correct ray before expiry",
    )


def test_a_closed_wall_cannot_authorize_travel_on_the_old_heading() -> None:
    """No known ray remains from the previously selected observation."""
    assert_that(
        inspect(64)[1][1:3],
        equal_to(("hold", ())),
        "The missing focus did not withdraw travel",
    )
