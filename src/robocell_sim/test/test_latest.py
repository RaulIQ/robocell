"""Event loop observations can be inspected without consuming them."""

import secrets

from hamcrest import assert_that, equal_to
from robocell_sim.ros.implementations.latest import Latest


def test_replacement_doesnt_change_an_existing_snapshot() -> None:
    """Capture a reading before replacing it on the next callback."""
    first, second = secrets.token_bytes(7), secrets.token_bytes(9)
    observation = Latest[bytes]()
    observation.write(first)
    snapshot = observation.read()
    observation.write(second)
    assert_that(
        (snapshot, observation.read(), observation.read()),
        equal_to(((first,), (second,), (second,))),
        "the old snapshot or the latest observation did not persist",
    )


def test_clearing_doesnt_revive_the_initial_observation() -> None:
    """Withdraw a replacement even when an initial value was supplied."""
    observation = Latest((secrets.token_bytes(11),))
    observation.write(secrets.token_bytes(15))
    observation.clear()
    assert_that(
        observation.read(),
        equal_to(()),
        "the initial observation did not stay withdrawn",
    )
