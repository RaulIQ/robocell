"""Camera views while the target passage itself is still unknown."""

from math import dist

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.inspection import Inspection
from robocell_sim.robot.interfaces.recovering import Snapshot


def strip(screen: int) -> Snapshot:
    """Place a short unseen continuation beyond a known straight strip."""
    width, length, barrier = 47, 30, 21
    cells = tuple(
        (screen if x == barrier else 0) if x < length else -1
        for _ in range(25)
        for x in range(width)
    )
    robot = (0.75, 1.25)
    return (
        (
            (cells, width, 0.1, (0.0, 0.0)),
            (
                lambda p: p,
                0.0,
                lambda p: (int(10 * p[0]), int(10 * p[1])),
                (2.55, 1.25),
            ),
            ("unknown", (), frozenset()),
        ),
        robot,
        lambda p: (p[0] - robot[0], p[1] - robot[1]),
    )


@pytest.mark.parametrize(
    ("screen", "travel"), [(0, 0.30), (-1, 0.0), (100, 0.0)]
)
def test_only_a_clear_approach_can_reveal_the_forward_gap(
    screen: int, travel: float
) -> None:
    """An occluded or isolated opening must not attract the robot."""
    mapping = strip(screen)
    goal = Inspection(mapping, (0, (), ()), 1.0, 5.2)(
        ((2.15, 1.25), (2.55, 1.25)), rotate=False
    )
    assert_that(
        round(dist(mapping[1], goal[0]), 3) if goal else 0.0,
        equal_to(travel),
        "The camera did not respect the reachable free component",
    )


def test_standoff_cannot_be_spent_on_observation() -> None:
    """Neither available step leaves enough room behind the capture."""
    goal = Inspection(strip(0), (0, (), ()), 1.65, 5.2)(
        ((2.15, 1.25), (2.55, 1.25)), rotate=False
    )
    assert_that(goal, equal_to(()), "An approach did not preserve separation")


def test_submillimetre_drift_cannot_restart_a_camera_turn() -> None:
    """Preserve the accepted camera goal while the same rays stay clear."""
    scene, robot, _ = strip(0)
    axis = ((2.15, 1.25), (2.55, 1.25))
    mapping: Snapshot = scene, robot, lambda p: (p[1] - 1.25, 0.75 - p[0])
    goal = Inspection(mapping, (0, (), ()), 1.0, 4.2)(axis, rotate=True)
    shifted: Snapshot = scene, (0.75002, 1.25), mapping[2]
    next_goal = Inspection(shifted, (1, goal, ()), 1.0, 4.1)(axis, rotate=True)
    assert_that(
        (bool(goal), next_goal),
        equal_to((True, goal)),
        "Pose drift did not keep the original turn alive",
    )
