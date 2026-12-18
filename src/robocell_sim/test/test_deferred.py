"""Tests for delivering ROS events on the panel thread."""

import queue
import threading
from collections.abc import Callable

from hamcrest import assert_that, equal_to
from robocell_sim.display.implementations.control.deferred import Deferred


def background(callback: Callable[[str], None]) -> None:
    """Publish the two navigation events outside the panel thread."""

    def publish() -> None:
        callback("goal accepted")
        callback("goal canceled")

    thread = threading.Thread(target=publish, daemon=True)
    thread.start()
    thread.join(timeout=1)


def test_background_callbacks_run_in_order_on_the_panel_thread() -> None:
    """Deliver queued events only when the panel processes them."""
    events = Deferred(queue.SimpleQueue())
    handled: list[tuple[str, int]] = []

    def record(event: str) -> None:
        handled.append((event, threading.get_ident()))

    background(events.callback(record))
    before = tuple(handled)
    events.dispatch()
    panel = threading.get_ident()
    assert_that(
        (before, handled),
        equal_to(((), [("goal accepted", panel), ("goal canceled", panel)])),
        "ROS callbacks did not run in order on the panel thread",
    )
