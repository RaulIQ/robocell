#!/usr/bin/env python3
"""Graphical ROS control with explicit key release and focus handling."""

from __future__ import annotations

import math
import queue
import threading
import tkinter as tk
from contextlib import ExitStack, suppress
from dataclasses import dataclass
from functools import partial
from tkinter import ttk
from typing import TYPE_CHECKING, Protocol, final, override

import rclpy
from rclpy.executors import ExternalShutdownException

from robocell_sim.display.implementations.control.buttons import Buttons
from robocell_sim.display.implementations.control.deferred import Deferred
from robocell_sim.display.implementations.control.feedback import Feedback
from robocell_sim.display.implementations.control.follow_view import (
    Labeled,
)
from robocell_sim.display.implementations.control.intent import Intent
from robocell_sim.display.implementations.control.keyboard import Keyboard
from robocell_sim.display.implementations.control.layout import Layout
from robocell_sim.display.implementations.control.readings import Readings
from robocell_sim.robot.implementations.command.held import Held
from robocell_sim.ros.implementations.clock.spinning import Spinning
from robocell_sim.ros.implementations.command.manual import Manual, Twist
from robocell_sim.ros.implementations.command.navigation import (
    Controls,
    Nav2,
    Shutdown,
)
from robocell_sim.ros.implementations.settings.declared import Declared
from robocell_sim.ros.messages import (
    Buffer,
    TransformListener,
)

if TYPE_CHECKING:
    from collections.abc import Callable, Mapping, MutableSequence, Sequence

    from rclpy.node import Node
    from rclpy.publisher import Publisher

    from robocell_sim.display.interfaces.keys import Keys
    from robocell_sim.ros.interfaces.navigation import Mode, Navigation
    from robocell_sim.ros.interfaces.topic import Topic


_LINEAR = (0.01, 0.26)
_ANGULAR = (0.1, 1.8)


@final
@dataclass(frozen=True)
class _Initial:
    """Validated manual motion settings."""

    _settings: Declared

    def __call__(self) -> Held:
        """Check both configured limits before taking control."""
        speed = self._settings.number("speed", _LINEAR[1])
        turn = self._settings.number("turn", _ANGULAR[1])
        if not math.isfinite(speed) or not _LINEAR[0] <= speed <= _LINEAR[1]:
            error = "Control panel speed must be between 0.01 and 0.26 m/s"
            raise ValueError(error)
        if not math.isfinite(turn) or not _ANGULAR[0] <= turn <= _ANGULAR[1]:
            error = "Control panel turn must be between 0.1 and 1.8 rad/s"
            raise ValueError(error)
        return Held(frozenset(), frozenset(), speed, turn)


class _Motion(Protocol):
    """Update the operator's display and repeat a held command."""

    def display(self) -> None: ...
    def repeat(self) -> None: ...


@final
@dataclass(frozen=True)
class _Publish(_Motion):
    """Selected velocity and panel readouts from one keyboard state."""

    _manual: Manual
    _readings: Readings
    _intent: Intent
    _focused: threading.Event

    @override
    def display(self) -> None:
        self._readings(self._intent())

    @override
    def repeat(self) -> None:
        if self._focused.is_set() and self._intent().velocity() != (0.0, 0.0):
            self()

    def __call__(self) -> None:
        """Send and display the current command."""
        held = self._intent()
        self._manual(held.velocity())
        self._readings(held)


@final
@dataclass(frozen=True)
class _Select:
    """Destination of the current keyboard commands."""

    _keys: Keys
    _selection: tk.StringVar
    _selected: MutableSequence[Topic]
    _topics: Mapping[str, Topic]

    def __call__(self) -> None:
        """Stop the previous source before changing the destination."""
        self._keys.stop()
        self._selected[0] = self._topics[self._selection.get()]


@final
@dataclass(frozen=True)
class _Observe:
    """Stop when focus leaves the application."""

    _window: tk.Tk
    _keys: Keys
    _focused: threading.Event
    _closed: threading.Event

    def __call__(self, status: ttk.Label, motion: _Motion) -> None:
        """Refresh focus without resuming old intent."""
        if self._closed.is_set():
            return
        if self._window.focus_displayof() is None:
            self._focused.clear()
            self._keys.stop()
            status.configure(
                text="Stopped · release keys before taking control"
            )
        else:
            self._focused.set()
        motion.display()


@final
@dataclass(frozen=True)
class _Focus:
    """Focus changes between child widgets."""

    _window: tk.Tk
    _observe: Callable[[], None]

    def __call__(self, _event: tk.Event[tk.Misc]) -> None:
        """Wait for Tk to transfer focus before checking the application."""
        self._window.after_idle(self._observe)


@final
@dataclass(frozen=True)
class _Halt:
    """A manual stop for both the selected destination and the robot."""

    _node: Node
    _keys: Keys
    _selected: Sequence[Topic]
    _robot: Topic

    def __call__(self) -> None:
        """Stop the robot even when the keyboard controls the cube."""
        self._keys.stop()
        if self._node.context.ok() and self._selected[0] is not self._robot:
            self._robot.publish(Twist())


@final
@dataclass(frozen=True)
class _Stop:
    """Withdrawal of both manual and autonomous motion."""

    _node: Node
    _halt: _Halt
    _cancel: tuple[Callable[[], None], ...]

    def __call__(self) -> None:
        """Stop manual motion before canceling navigation."""
        self._halt()
        if self._node.context.ok():
            for cancel in self._cancel:
                cancel()


@final
@dataclass(frozen=True)
class _Press:
    """Emergency shortcuts shared by manual and autonomous motion."""

    _keys: Keys
    _focused: threading.Event
    _stop: _Stop

    def __call__(self, event: tk.Event[tk.Misc]) -> str:
        """Propagate the focused stop shortcuts to navigation."""
        result = self._keys.press(event)
        if self._focused.is_set() and event.keysym in {"Escape", "space", "k"}:
            self._stop()
        return result


@final
@dataclass(frozen=True)
class _Close:
    """Orderly panel shutdown."""

    _window: tk.Tk
    _closed: threading.Event
    _stop: _Stop

    def __call__(self) -> None:
        """Send zero before releasing the window and ROS resources."""
        if not self._closed.is_set():
            try:
                self._stop()
            finally:
                self._closed.set()
                self._window.destroy()


@final
@dataclass(frozen=True)
class _Pulse:
    """Navigation updates and held commands independent of key repeat."""

    _window: tk.Tk
    _dispatch: Callable[[], None]
    _refresh: tuple[Callable[[], None], ...]
    _drive: _Motion

    def __call__(
        self,
        active: Callable[[], bool],
        ready: Callable[[], bool],
        close: _Close,
    ) -> None:
        """Dispatch ROS events and refresh manual motion every 50 ms."""
        if not active() or not ready():
            close()
            return
        self._dispatch()
        for refresh in self._refresh:
            refresh()
        self._drive.repeat()
        self._window.after(50, self, active, ready, close)


@final
@dataclass(frozen=True)
class _Refresh:
    """Navigation decisions rendered after every batch of ROS callbacks."""

    _request: Navigation
    _feedback: Feedback

    def __call__(self) -> None:
        """Update both modes before displaying their shared status."""
        self._request.update()
        self._feedback(
            self._request.status(), available=self._request.available()
        )


@final
@dataclass(frozen=True)
class _Mode:
    """Button and status line for a navigation mode."""

    _frame: ttk.Frame
    _request: Navigation

    def __call__(self, mode: Mode, title: str, row: int) -> Labeled:
        """Place one mode below the manual controls."""
        button = ttk.Button(
            self._frame, text=title, command=partial(self._request.toggle, mode)
        )
        status = ttk.Label(self._frame)
        button.grid(row=row, column=0, columnspan=2, sticky="ew", pady=(8, 0))
        status.grid(row=row + 1, column=0, columnspan=2, sticky="w")
        return Labeled(status, button)


@final
@dataclass(frozen=True)
class _Autonomy:
    """Optional cube controls and navigation goals."""

    _node: Node
    _frame: ttk.Frame
    _events: Deferred
    _mapping: tuple[Buffer, ...]

    def __call__(
        self, keys: Keys, halt: _Halt, selected: MutableSequence[Topic]
    ) -> tuple[Navigation, ...]:
        """Install Follow and Home only when their inputs exist."""
        if not Declared(self._node).flag("fake_target", default=False):
            return ()
        cube = self._node.create_publisher(Twist, "/cube/cmd_vel", 1)
        selection = tk.StringVar(self._frame, value="Robot")
        select = _Select(
            keys, selection, selected, {"Robot": selected[0], "Cube": cube}
        )
        for column, name in enumerate(("Robot", "Cube")):
            ttk.Radiobutton(
                self._frame,
                text=name,
                value=name,
                variable=selection,
                command=select,
            ).grid(row=7, column=column, sticky="w", pady=(12, 0))
        connection = Nav2(self._node)
        request = connection.navigation(
            connection.client(),
            Controls(halt, self._events.callback),
            mapping=self._mapping,
        )
        return (request,)


@final
@dataclass(frozen=True)
class _Navigation:
    """Navigation indicators for the active modes."""

    _frame: ttk.Frame

    def __call__(
        self, request: Navigation, mapping: tuple[Buffer, ...]
    ) -> Callable[[], None]:
        """Initialize Follow and Home from the current navigation state."""
        mode = _Mode(self._frame, request)
        feedback = Feedback(
            mode("follow", "Follow cube", 8),
            (mode("home", "Home", 10),) if mapping else (),
        )
        feedback(request.status(), available=request.available())
        return _Refresh(request, feedback)


@final
@dataclass(frozen=True)
class _Panel:
    """Control panel event handlers."""

    _window: tk.Tk
    _node: Node
    _lock: Publisher
    _mapping: tuple[Buffer, ...]

    def __call__(
        self,
        commands: queue.SimpleQueue[Held],
        selected: MutableSequence[Topic],
        events: Deferred,
    ) -> tuple[_Close, _Pulse]:
        """Connect the current motion to the keyboard and navigation."""
        frame, linear, angular, status = Layout(self._window)()
        focused, closed = threading.Event(), threading.Event()
        publish = _Publish(
            Manual(self._node.context, selected),
            Readings((linear, angular, status), focused),
            Intent(commands),
            focused,
        )
        keys = Keyboard(self._window, commands, (focused, {}), publish)
        halt = _Halt(self._node, keys, selected, selected[0])
        requests = _Autonomy(self._node, frame, events, self._mapping)(
            keys, halt, selected
        )
        refresh = tuple(_Navigation(frame)(r, self._mapping) for r in requests)
        _Bindings(self._window, frame, keys, focused)(
            closed,
            status,
            publish,
            _Stop(self._node, halt, tuple(r.stop for r in requests)),
        )
        close = _Close(
            self._window,
            closed,
            _Stop(
                self._node,
                halt,
                tuple(
                    Shutdown(r, events.dispatch, self._lock) for r in requests
                ),
            ),
        )
        return close, _Pulse(self._window, events.dispatch, refresh, publish)


@final
@dataclass(frozen=True)
class _Bindings:
    """Keyboard, focus, stop and window events."""

    _window: tk.Tk
    _frame: ttk.Frame
    _keys: Keys
    _focused: threading.Event

    def __call__(
        self,
        closed: threading.Event,
        status: ttk.Label,
        motion: _Motion,
        stop: _Stop,
    ) -> None:
        """Install all emergency exits before starting the event loop."""
        Buttons(self._frame)(self._keys, stop)
        self._window.bind("<KeyPress>", _Press(self._keys, self._focused, stop))
        self._window.bind("<KeyRelease>", self._keys.release)
        observe = _Observe(self._window, self._keys, self._focused, closed)
        focus = _Focus(self._window, partial(observe, status, motion))
        self._window.bind("<FocusIn>", focus)
        self._window.bind("<FocusOut>", focus)
        motion.display()


@final
@dataclass(frozen=True)
class _Run:
    """Panel event loop inside the ROS spin lifetime."""

    _window: tk.Tk
    _node: Node

    def __call__(self, close: _Close, pulse: _Pulse) -> None:
        """Stop on window closure or ROS shutdown."""
        self._window.protocol("WM_DELETE_WINDOW", close)
        spin = Spinning(self._node)()
        with spin, ExitStack() as resources:
            resources.callback(close)
            self._window.after(
                50, pulse, spin.running, self._node.context.ok, close
            )
            with suppress(KeyboardInterrupt, ExternalShutdownException):
                self._window.mainloop()


def main() -> None:
    """Run the operator panel and keep transform subscriptions alive."""
    rclpy.init()
    node = rclpy.create_node("control_panel")
    settings = Declared(node)
    commands: queue.SimpleQueue[Held] = queue.SimpleQueue()
    commands.put(_Initial(settings)())
    mapping = (
        (Buffer(node=node),) if settings.flag("slam", default=False) else ()
    )
    _listeners = tuple(TransformListener(buffer, node) for buffer in mapping)
    window = tk.Tk()
    _Run(window, node)(
        *_Panel(window, node, Nav2(node).inhibit(), mapping)(
            commands,
            [node.create_publisher(Twist, "/cmd_vel", 1)],
            Deferred(queue.SimpleQueue()),
        )
    )


if __name__ == "__main__":
    main()
