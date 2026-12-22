"""Panel shutdown when the callback thread fails during operation."""

import tkinter as tk
from functools import partial

import pytest
import rclpy
from hamcrest import assert_that, equal_to
from rclpy.node import Node
from rclpy.utilities import ok
from robocell_sim.display.implementations.control.buttons import Buttons
from robocell_sim.display.implementations.control.layout import Layout
from robocell_sim.display.implementations.control.readings import Readings
from robocell_sim.panel import main


def loop(window: tk.Tk, events: list[str]) -> None:
    """Process real Tcl timers and record the reason the event loop ended."""
    deadline = window.after(2000, window.setvar, "exit", "timeout")
    window.tk.call("vwait", "exit")
    window.after_cancel(deadline)
    events.append(window.getvar("exit"))


def display(patch: pytest.MonkeyPatch, events: list[str]) -> None:
    """Keep Tcl event delivery without requiring a graphical display."""
    window = tk.Tk(useTk=False)
    window.tk.eval("proc bind {args} {}; proc wm {args} {}")
    patch.setattr(window, "destroy", partial(window.setvar, "exit", "closed"))
    patch.setattr(window, "mainloop", partial(loop, window, events))
    patch.setattr(tk, "Tk", lambda: window)
    patch.setattr(Layout, "__call__", lambda _: (window,) * 4)
    patch.setattr(Buttons, "__call__", lambda *_: None)
    patch.setattr(Readings, "__call__", lambda *_: None)


def crash(error: RuntimeError, node: Node) -> None:
    """Interrupt spin while callbacks are still expected."""
    if node.context.ok():
        raise error


def test_panel_closes_on_spin_failure_before_the_next_refresh(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Tk must leave its event loop and propagate the callback failure."""
    events: list[str] = []
    display(monkeypatch, events)
    failure = RuntimeError("Callback failed")
    monkeypatch.setattr(rclpy, "spin", partial(crash, failure))
    with pytest.raises(RuntimeError) as error:
        main()
    assert_that(
        (events, error.value, ok()),
        equal_to((["closed"], failure, False)),
        "the panel did not close during the event loop with the original error",
    )
