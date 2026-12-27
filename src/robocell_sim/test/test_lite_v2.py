"""Migrate both Lite policies without changing their decisions."""

import pytest
from hamcrest import assert_that, equal_to

from test.test_lite import corridor, tick

try:
    from robocell_lite.v2 import Bridge
    from robocell_sim.lite import Lite
    from robocell_sim.lite_v2 import Follow
except ModuleNotFoundError as error:
    if error.name not in {"robocell_lite", "robocell_lite.v2"}:
        raise
    pytestmark = pytest.mark.skip(reason="Optional Lite v2 is absent")


@pytest.mark.parametrize("predictive", [True, False])
def test_migration_preserves_search_and_prediction(*, predictive: bool) -> None:
    """Compare every command, mode and forecast across the loss."""
    reference = Lite("blue", predictive)
    migrated = Bridge(Follow(Lite("blue", predictive)))
    floor = corridor()
    observations = (
        tick(0, floor, (0, "blue", 0.55)),
        tick(0.2, floor, (0.2, "blue", 0.75)),
        tick(0.4, floor, (0.4, "blue", 0.95)),
        tick(0.8, floor),
        tick(1, floor),
        tick(1.2, floor, (1.2, "blue", 1.8)),
    )
    reference.reset()
    migrated.reset()
    assert_that(
        [migrated.step(view) for view in observations],
        equal_to([reference.step(view) for view in observations]),
        "Migration did not preserve the original decisions and diagnostics",
    )
