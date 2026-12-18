"""Wall pacing independent of ROS, displays and wall time."""

from hamcrest import assert_that, equal_to
from robocell_sim.hardware.implementations.physics.frames import Frames


def test_wall_pacing_accounts_for_time_spent_drawing() -> None:
    """Sleep only for the unused part of each frame."""
    ticks = iter([3.0, 3.125, 3.1875, 3.25, 3.5, 3.625])
    waits: list[float] = []
    observed = list(Frames(0.125, 0.5, ticks.__next__, waits.append))
    assert_that(
        (observed, waits),
        equal_to(([(3.125, 0.125), (3.25, 0.125)], [0.0625, 0.0])),
        "wall pacing did not account for a slow frame or the duration limit",
    )
