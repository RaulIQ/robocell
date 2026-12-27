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


def snapshot(wall: int, screen: tuple[int, int] = (0, 0)) -> Snapshot:
    """Place a wall ending at a visible frontier."""
    cells = [-1] * (65 * 41)
    for y in range(13, 24):
        cells[65 * y : 65 * y + 64] = [0] * 64
    cells[65 * 24 : 65 * 24 + wall] = [100] * wall
    cells[65 * screen[1] + screen[0]] = 100
    area = Lookout(Floor(cells, 65), 0.05, (33, 18)).reached()
    return (
        (
            (cells, 65, 0.05, (-0.025, -0.025)),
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
    return update(state, snapshot(wall))


def update(state: Loss, mapping: Snapshot) -> tuple[Loss, Decision]:
    """Apply one observation without a new capture."""
    track: Track = (
        (
            (0, (-1.5, 1.95)),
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
        mapping,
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


def shared_view() -> Snapshot:
    """Reveal two separate openings from the known side of the wall."""
    scene, robot, base = snapshot(50)
    cells = list(scene[0][0])
    cells[65 * 24 + 43 : 65 * 24 + 46] = [-1] * 3
    lookout = Lookout(Floor(cells, 65), 0.05, (33, 18))
    reason, points, area = lookout.observe(
        ((29, 30), (34, 30)), lookout.reached()
    )
    return (
        (
            (cells, *scene[0][1:]),
            scene[1],
            (reason, tuple((x * 0.05, y * 0.05) for x, y in points), area),
        ),
        robot,
        base,
    )


def test_shared_observation_replaces_an_old_heading_without_a_target_path() -> (
    None
):
    """Keep both openings in view when a nearby old goal is reachable."""
    mapping = shared_view()
    point = mapping[0][2][1][0]
    yaw = atan2(4, 16)
    loss, _ = inspect(0)
    state: Loss = loss[0], loss[1], loss[2], (0, (point, yaw + 0.12), ())
    _, decision = update(state, mapping)
    assert_that(
        decision,
        equal_to(("shared", "travel", (point, yaw), ())),
        "The shared observation did not keep its own heading and empty path",
    )


@pytest.mark.parametrize(
    ("screen", "action"),
    [
        ((38, 18), "hold"),
        ((38, 21), "hold"),
        ((39, 18), "travel"),
        ((38, 22), "travel"),
        ((31, 18), "travel"),
    ],
)
def test_only_occupied_floor_in_the_forward_sweep_stops_travel(
    screen: tuple[int, int], action: str
) -> None:
    """Withdraw motion at the braking margin and retain the episode."""
    loss, _ = inspect(0)
    state, decision = update(loss, snapshot(0, screen))
    assert_that(
        (decision[1], state[0], state[3][2]),
        equal_to((action, loss[0], ())),
        "The predictive guard did not respect the forward footprint",
    )


def test_turning_toward_a_wall_requires_a_fresh_braking_check() -> None:
    """An obstacle just to the side moves ahead as the base turns."""
    loss, _ = inspect(0)
    scene, robot, base = snapshot(0, (33, 23))
    blocked, hold = update(
        loss, (scene, robot, lambda p: (base(p)[1], -base(p)[0]))
    )
    _, resumed = update(blocked, (scene, robot, base))
    assert_that(
        (hold[1], resumed[1]),
        equal_to(("hold", "travel")),
        "A changed heading did not refresh the braking check on the same map",
    )


def shift(screen: tuple[int, int], point: Point, corner: int) -> Snapshot:
    """Apply a small base correction and change a distant wall."""
    scene, _, _ = snapshot(corner, screen)
    return scene, point, lambda p: (p[0] - point[0], p[1] - point[1])


@pytest.mark.parametrize(
    ("screen", "outside", "inside", "clear"),
    [
        ((38, 18), (1.635, 0.9), (1.636, 0.9), (1.62, 0.9)),
        ((36, 21), (1.65, 0.863), (1.65, 0.864), (1.65, 0.85)),
        ((33, 21), (1.6505, 0.9), (1.6495, 0.9), (1.67, 0.9)),
    ],
)
def test_small_pose_changes_cannot_oscillate_across_a_braking_boundary(
    screen: tuple[int, int], outside: Point, inside: Point, clear: Point
) -> None:
    """Only material clearance permits travel again on a changing map."""
    loss, _ = inspect(0)
    actions = []
    for corner, point in enumerate((outside, inside, outside, clear)):
        loss, decision = update(loss, shift(screen, point, corner))
        actions.append(decision[1])
    assert_that(
        actions,
        equal_to(["travel", "hold", "hold", "travel"]),
        "Position jitter did not leave the braking stop latched",
    )


def gap(label: int) -> Snapshot:
    """Face away from an unfinished strip of known floor."""
    scene, robot, _ = snapshot(64)
    tip, border = 53, 12
    cells = tuple(
        label if i % 65 >= tip or i // 65 == border else value
        for i, value in enumerate(scene[0][0])
    )
    return (
        (
            (cells, *scene[0][1:]),
            (lambda p: (p[1], 0.90), *scene[1][1:3], (2.35, 0.90)),
            ("unknown", (), frozenset()),
        ),
        robot,
        lambda p: (p[1] - 0.90, 1.65 - p[0]),
    )


@pytest.mark.parametrize(("label", "action"), [(-1, "travel"), (100, "hold")])
def test_only_an_open_gap_warrants_a_turn(label: int, action: str) -> None:
    """Rotate on clear floor without entering an unverified cell."""
    state, _ = inspect(50)
    mapping = gap(label)
    _, decision = update(state, mapping)
    limit = 0.35
    goal = decision[2]
    assert_that(
        (
            decision[1],
            bool(goal and goal[0] == mapping[1] and abs(goal[1]) < limit),
            decision[3],
        ),
        equal_to((action, label == -1, ())),
        "An unfinished corridor did not receive a safe stationary view",
    )


def test_a_turn_cannot_outlive_the_capture_budget() -> None:
    """Leave no time to rotate toward the opening."""
    (_, status, version, travel), _ = inspect(50)
    episode = (b"F" * 16, 1_100_000_000, 10_400_000_001)
    _, decision = update((episode, status, version, travel), gap(-1))
    assert_that(
        decision[1], equal_to("hold"), "An impossible turn did not stop"
    )


def test_a_completed_turn_cannot_repeat_at_the_same_position() -> None:
    """Retire the known side of this opening after one attempt."""
    state, _ = inspect(50)
    mapping = gap(-1)
    active, _ = update(state, mapping)
    retired = Recovery(active).reject(10_500_000_000, mapping[1])
    _, decision = update(retired, mapping)
    assert_that(
        decision[1], equal_to("hold"), "The completed view did not stay retired"
    )


def test_an_exhausted_path_can_request_a_view_before_expiry() -> None:
    """Look past the end of a route whose stand-off is no longer reachable."""
    (episode, status, _, _), _ = inspect(50)
    (terrain, projection, _), robot, frame = gap(-1)
    path = ((1.7, 0.9), (2.45, 0.9))
    area = Lookout(
        Floor(terrain[0], terrain[1]), terrain[2], (33, 18)
    ).reached()
    scene = (
        terrain,
        (*projection[:3], path[0]),
        ("passage", (path[-1],), area),
    )
    version = (1, scene, (episode[0], episode[1], 1, 1), (path, "planned"))
    travel = (0, (), ((1.92, 0.90),))
    state, decision = update(
        (episode, status, version, travel), (scene, robot, frame)
    )
    assert_that(
        (decision[:2], state[0], bool(decision[3] and decision[3][2] > 0)),
        equal_to((("survey", "travel"), episode, True)),
        "An exhausted path did not seek a view on its own clock",
    )
