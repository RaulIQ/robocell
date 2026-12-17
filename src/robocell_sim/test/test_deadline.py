"""Follow expiry without ROS clocks or message objects."""

from secrets import randbelow, token_bytes

from hamcrest import assert_that, equal_to, same_instance
from robocell_sim.robot.implementations.following.deadline import Deadline


def test_a_previous_request_cannot_expire_the_same_sighting() -> None:
    """Keep the request distinct even when a cached observation is reused."""
    stamp = randbelow(1_000_000) + 1
    request = token_bytes(16)
    deadline = (
        Deadline().remember(stamp).toggle(request, stamp - 1, cached=True)
    )
    assert_that(
        deadline.expire(token_bytes(16), stamp),
        same_instance(deadline),
        "a previous request did not leave the current deadline intact",
    )


def test_a_superseded_expiry_rearms_once_from_the_cached_observation() -> None:
    """Preserve the exact acquisition time when the planner rearms."""
    stamp = randbelow(1_000_000) + 1
    request = token_bytes(16)
    deadline = (
        Deadline().remember(stamp).toggle(request, stamp - 1, cached=True)
    )
    rearmed = deadline.expire(request, stamp - 1)
    later = rearmed.remember(stamp + 1)
    assert_that(
        later.expire(request, stamp - 1).signal(),
        equal_to((request, stamp)),
        "replaying a superseded expiry did not preserve the first rearm",
    )
