"""Lifetimes of optional display processes."""

import multiprocessing
from argparse import Namespace
from functools import partial
from multiprocessing.synchronize import Event

import mujoco
import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.display.implementations.route.window import Window
from robocell_sim.display.implementations.windows import Windows


def show(started: Event, stop: Event) -> None:
    """Keep the child window open until the test requests shutdown."""
    started.set()
    stop.wait(timeout=10)


def test_a_route_window_cannot_outlive_the_workshop(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Close a real child even when its window is still waiting for events."""
    context = multiprocessing.get_context("spawn")
    started = context.Event()
    monkeypatch.setattr(Window, "show", partial(show, started, context.Event()))
    before = set(multiprocessing.active_children())
    options = Namespace(route="true", camera="false")
    with Windows(
        options, mujoco.MjModel.from_xml_string("<mujoco/>"), (31, 23), context
    )():
        opened = started.wait(timeout=3)
    assert_that(
        (opened, set(multiprocessing.active_children()) - before),
        equal_to((True, set())),
        "the workshop did not start and stop its route process",
    )
