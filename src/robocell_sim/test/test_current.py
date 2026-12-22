"""Navigation state across independently delivered callbacks."""

from secrets import token_bytes
from threading import Thread

from hamcrest import assert_that, equal_to
from robocell_sim.ros.implementations.command.current import Current


def test_a_transition_belongs_to_its_loop_across_threads() -> None:
    """Read an earlier callback's decision outside its thread."""
    initial = token_bytes(16)
    updated = token_bytes(16)
    first = Current(initial)
    second = Current(initial)
    thread = Thread(target=first.record, args=(updated,))
    thread.start()
    thread.join(timeout=1.0)
    assert_that(
        (first.read(), second.read()),
        equal_to((updated, initial)),
        "the transition did not stay with its navigation loop",
    )
