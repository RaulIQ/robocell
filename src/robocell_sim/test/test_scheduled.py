"""Display and diagnostic deadlines follow simulated time."""

import mujoco
import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.hardware.implementations.physics.scheduled import Scheduled

from test.noted import Noted


@pytest.mark.parametrize("period", [0.1, 0.2, 1.0, 1 / 30, 0.5])
def test_first_frame_and_delayed_frames_preserve_the_original_deadlines(
    period: float,
) -> None:
    """Consume only one overdue deadline per frame, without drifting."""
    data = mujoco.MjData(mujoco.MjModel.from_xml_string("<mujoco/>"))
    moments: list[float] = []
    due = iter(Scheduled(data, period))
    report = Noted(moments.append, data)
    for moment in (
        0.0,
        period / 2,
        2.5 * period,
        2.6 * period,
        2.7 * period,
        3 * period,
    ):
        data.time = moment
        if next(due):
            report.publish()
    assert_that(
        moments,
        equal_to([0.0, 2.5 * period, 2.6 * period, 3 * period]),
        "the schedule did not preserve the first frame and deadline",
    )
