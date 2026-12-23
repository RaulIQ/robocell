"""Navigation ticks and shutdown in the operator panel."""

import sys
import tkinter as tk
from collections.abc import Callable
from functools import partial
from tkinter import ttk
from types import SimpleNamespace
from typing import TYPE_CHECKING

import pytest
import rclpy
from hamcrest import assert_that, equal_to
from rclpy.node import Node
from rclpy.utilities import ok, try_shutdown
from robocell_sim.display.implementations.control.buttons import Buttons
from robocell_sim.display.implementations.control.layout import Layout
from robocell_sim.display.implementations.control.readings import Readings
from robocell_sim.panel import main
from robocell_sim.robot.implementations.following.pursuit import Pursuit
from robocell_sim.robot.implementations.following.returning import Return
from robocell_sim.ros.implementations.command.manual import Manual
from robocell_sim.ros.implementations.command.navigation import Controls, Nav2
from robocell_sim.ros.interfaces.navigation import Status

if TYPE_CHECKING:
    from robocell_sim.robot.implementations.command.held import Held


def loop(window: tk.Tk, events: list[str]) -> None:
    """Process real Tcl timers and record the reason the event loop ended."""
    deadline = window.after(2000, window.setvar, "exit", "timeout")
    window.tk.call("vwait", "exit")
    window.after_cancel(deadline)
    events.append(window.getvar("exit"))


def display(patch: pytest.MonkeyPatch, events: list[str]) -> tk.Tk:
    """Keep Tcl event delivery without requiring a graphical display."""
    window = tk.Tk(useTk=False)
    window.tk.eval("proc bind {args} {}; proc wm {args} {}")
    patch.setattr(window, "destroy", partial(window.setvar, "exit", "closed"))
    patch.setattr(window, "mainloop", partial(loop, window, events))
    patch.setattr(tk, "Tk", lambda: window)
    patch.setattr(Layout, "__call__", lambda _: (window,) * 4)
    patch.setattr(Buttons, "__call__", lambda *_: None)
    patch.setattr(Readings, "__call__", lambda *_: None)
    return window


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


def navigation(
    log: list[object],
    _client: object,
    controls: Controls,
    *,
    mapping: object,
) -> SimpleNamespace:
    """Queue an action event and trace the navigation decisions."""
    controls(log.append)("dispatch")
    return SimpleNamespace(
        toggle=lambda _: None,
        update=partial(log.append, "update"),
        stop=partial(log.append, "stop"),
        available=lambda: bool(mapping),
        status=lambda: Status(
            Pursuit(_intent="stop", _stage="idle", _visible=False).status(),
            "ready",
            (Return(), "ready"),
            _released=True,
        ),
    )


def simulate(keys: dict[str, Callable[..., None]], log: list[object]) -> None:
    """Hold forward through the first tick and press Stop before the next."""
    keys["<FocusIn>"](tk.Event())
    keys["<KeyPress>"](SimpleNamespace(keysym="Up"))
    log.clear()
    keys["tick"]()
    keys["stop"]()
    keys["tick"]()


def schedule(
    bindings: dict[str, Callable[..., None]],
    log: list[object],
    delay: int,
    callback: Callable[[], None],
) -> None:
    """Retain the next tick without depending on wall time."""
    log.append(delay)
    bindings["tick"] = callback


def panel(patch: pytest.MonkeyPatch, log: list[object]) -> None:
    """Exercise the real panel bindings without a graphical display."""
    window = display(patch, [])
    bindings: dict[str, Callable[..., None]] = {}
    patch.setattr(window, "bind", bindings.__setitem__)
    patch.setattr(window, "focus_displayof", lambda: window)
    patch.setattr(window, "after_idle", lambda callback: callback())
    patch.setattr(window, "mainloop", partial(simulate, bindings, log))
    patch.setattr(
        window,
        "after",
        lambda delay, callback, *args: schedule(
            bindings, log, delay, partial(callback, *args)
        ),
    )
    patch.setattr(
        Buttons,
        "__call__",
        lambda _, _keys, stop: bindings.update(stop=stop),
    )
    patch.setattr(Manual, "__call__", lambda _, speed: log.append(speed[0]))


@pytest.mark.parametrize("home", [True, False])
def test_panel_refreshes_navigation_before_repeating_held_motion(
    monkeypatch: pytest.MonkeyPatch, *, home: bool
) -> None:
    """Stop publishes zero before cancellation and prevents another drive."""
    log: list[object] = []
    panel(monkeypatch, log)
    widget = SimpleNamespace(
        grid=lambda **_: None,
        state=lambda _: None,
        configure=lambda **options: log.append(options["text"]),
    )
    for kind in ("Button", "Radiobutton", "Label"):
        monkeypatch.setattr(ttk, kind, lambda *_, **_options: widget)
    monkeypatch.setattr(Nav2, "navigation", partial(navigation, log))
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "panel",
            "--ros-args",
            "-p",
            "fake_target:=true",
            "-p",
            "speed:=0.19",
            "-p",
            f"slam:={str(home).lower()}",
        ],
    )
    main()
    refresh = [
        "update",
        "Follow cube",
        "Target ready",
        *(["Home", "Home ready"] if home else []),
    ]
    assert_that(
        log,
        equal_to(
            [
                "dispatch",
                *refresh,
                0.19,
                50,
                0.0,
                "stop",
                *refresh,
                50,
                0.0,
                "stop",
            ]
        ),
        "the panel did not refresh in order or repeated motion after Stop",
    )


def test_panel_starts_at_the_held_speed_limits(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A first increase cannot alter either default speed."""
    window = display(monkeypatch, [])
    monkeypatch.setattr(window, "mainloop", lambda: None)
    readings: list[Held] = []
    monkeypatch.setattr(
        Readings,
        "__call__",
        lambda _, held: readings.append(held),
    )
    main()
    held = readings[0]
    assert_that(
        (held.speeds(), held.press("w").press("e").speeds()),
        equal_to(((0.26, 1.8), (0.26, 1.8))),
        "the panel and held controls did not agree on the maximum speeds",
    )


@pytest.mark.parametrize(
    ("name", "value"),
    [("speed", 0.0099), ("speed", 0.2601), ("turn", 0.0999), ("turn", 1.8001)],
)
def test_panel_cannot_start_outside_the_held_range(
    name: str, value: float, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Reject speeds just beyond the keyboard adjustment range."""
    monkeypatch.setattr(
        sys,
        "argv",
        ["panel", "--ros-args", "-p", f"{name}:={value}"],
    )
    try:
        with pytest.raises(ValueError, match="must be between") as error:
            main()
    finally:
        try_shutdown()
    assert_that(
        str(error.value).startswith(f"Control panel {name} must be between"),
        equal_to(obj=True),
        "panel did not identify the invalid speed",
    )
