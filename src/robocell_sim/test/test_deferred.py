"""Tests for delivering ROS events on the panel thread."""

import queue
import threading

from hamcrest import assert_that, equal_to
from robocell_sim.display.implementations.control.deferred import Deferred


def test_background_callbacks_run_in_order_on_the_panel_thread() -> None:
    """Deliver queued events only when the panel processes them."""
    events = Deferred(queue.SimpleQueue())
    handled: list[tuple[str, int]] = []
    callback = events.callback(
        lambda event: handled.append((event, threading.get_ident()))
    )

    def publish() -> None:
        callback("goal accepted")
        callback("goal canceled")

    thread = threading.Thread(target=publish, daemon=True)
    thread.start()
    thread.join(timeout=1)
    before = tuple(handled)
    events.dispatch()
    panel = threading.get_ident()
    assert_that(
        (before, handled),
        equal_to(((), [("goal accepted", panel), ("goal canceled", panel)])),
        "ROS callbacks did not run in order on the panel thread",
    )
