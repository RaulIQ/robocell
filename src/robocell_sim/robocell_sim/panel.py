#!/usr/bin/env python3
"""Graphical ROS control with explicit key release and focus handling."""

from __future__ import annotations

import math
import queue
import threading
import tkinter as tk
from contextlib import suppress
from tkinter import ttk
from typing import TYPE_CHECKING

import rclpy
from rclpy.executors import ExternalShutdownException

from robocell_sim.display.implementations.control.deferred import Deferred
from robocell_sim.display.implementations.control.follow_view import Labeled, present
from robocell_sim.display.implementations.control.intent import Intent
from robocell_sim.display.implementations.control.keyboard import Keyboard
from robocell_sim.display.implementations.control.layout import Layout, controls
from robocell_sim.display.implementations.control.readings import Readings
from robocell_sim.robot.implementations.command.held import Held
from robocell_sim.ros.implementations.clock.spinning import Spinning
from robocell_sim.ros.implementations.command.manual import Manual, Twist
from robocell_sim.ros.implementations.command.navigation import (
    Controls,
    client,
    inhibit,
    navigation,
    shutdown,
)
from robocell_sim.ros.implementations.settings.declared import Declared
from robocell_sim.ros.messages import (
    Buffer,
    TransformListener,
)

if TYPE_CHECKING:
    from robocell_sim.ros.interfaces.navigation import Navigation
    from robocell_sim.ros.interfaces.topic import Topic


_LINEAR = (0.01, 0.26)
_ANGULAR = (0.1, 1.8)


rclpy.init()
node = rclpy.create_node("control_panel")
settings = Declared(node)
speed = settings.number("speed", _LINEAR[1])
turn = settings.number("turn", _ANGULAR[1])
if not math.isfinite(speed) or not _LINEAR[0] <= speed <= _LINEAR[1]:
    error = "Control panel speed must be between 0.01 and 0.26 m/s"
    raise ValueError(error)
if not math.isfinite(turn) or not _ANGULAR[0] <= turn <= _ANGULAR[1]:
    error = "Control panel turn must be between 0.1 and 1.8 rad/s"
    raise ValueError(error)
events = Deferred(queue.SimpleQueue())
commands: queue.SimpleQueue[Held] = queue.SimpleQueue()
commands.put(Held(frozenset(), frozenset(), speed, turn))
topic = node.create_publisher(Twist, "/cmd_vel", 1)
lock = inhibit(node)
cube = (
    node.create_publisher(Twist, "/cube/cmd_vel", 1)
    if settings.flag("fake_target", default=False)
    else None
)
home_buffer = (
    Buffer(node=node) if settings.flag("slam", default=False) else None
)
home_listener = (
    TransformListener(home_buffer, node) if home_buffer is not None else None
)
window = tk.Tk()
frame, linear, angular, status = Layout(window)()
selection = tk.StringVar(window, value="Robot")
selected: list[Topic] = [topic]
following = ttk.Label(frame)
requests: list[Navigation] = []
focused = threading.Event()
closed = threading.Event()
releases: dict[str, str] = {}


intent = Intent(commands)
readings = Readings((linear, angular, status), focused)
manual = Manual(node.context, selected)


def publish() -> None:
    """Send and display the current command."""
    manual(intent().velocity())
    readings(intent())


def select() -> None:
    """Stop the previous source before changing the destination."""
    keys.stop()
    selected[0] = (
        cube if cube is not None and selection.get() == "Cube" else topic
    )


def focus(_event: tk.Event[tk.Misc]) -> None:
    """Check focus after Tk has transferred it between child widgets."""
    window.after_idle(observe)


def observe() -> None:
    """Stop when focus leaves the application without resuming old intent."""
    if closed.is_set():
        return
    if window.focus_displayof() is None:
        focused.clear()
        keys.stop()
        status.configure(text="Stopped · release keys before taking control")
    else:
        focused.set()
    readings(intent())


def pulse() -> None:
    """Refresh valid held intent independently of character repeat."""
    if not node.context.ok():
        close()
        return
    events.dispatch()
    if requests:
        requests[0].update()
        present(requests[0].status(), follow, home, available=requests[0].available())
    if focused.is_set() and intent().velocity() != (0.0, 0.0):
        publish()
    window.after(50, pulse)


def stop() -> None:
    """Stop manual motion and cancel autonomous navigation."""
    halt()
    if node.context.ok() and requests:
        requests[0].stop()


def halt() -> None:
    """Stop manual motion even when the keyboard controls the cube."""
    keys.stop()
    if node.context.ok() and selected[0] is not topic:
        topic.publish(Twist())


def press(event: tk.Event[tk.Misc]) -> str:
    """Apply the stop shortcuts to manual and autonomous motion."""
    result = keys.press(event)
    if focused.is_set() and event.keysym in {"Escape", "space", "k"}:
        stop()
    return result


def close() -> None:
    """Send zero before closing the window and releasing ROS resources."""
    if not closed.is_set():
        halt()
        if node.context.ok() and requests:
            shutdown(requests[0], events.dispatch, lock)
        closed.set()
        window.destroy()


keys = Keyboard(window, commands, (focused, releases), publish)
controls(frame, keys, stop)
if cube is not None:
    for column, name in enumerate(("Robot", "Cube")):
        ttk.Radiobutton(
            frame, text=name, value=name, variable=selection, command=select
        ).grid(row=7, column=column, sticky="w", pady=(12, 0))
    follow_button = ttk.Button(frame, text="Follow cube")
    if home_buffer is not None:
        home_button = ttk.Button(frame, text="Home")
        home_status = ttk.Label(frame)
        home_button.grid(
            row=10, column=0, columnspan=2, sticky="ew", pady=(8, 0)
        )
        home_status.grid(row=11, column=0, columnspan=2, sticky="w")
    follow = Labeled(following, follow_button)
    home = Labeled(home_status, home_button) if home_buffer is not None else None
    requested = navigation(
        node,
        client(node),
        Controls(halt, events.callback),
        mapping=home_buffer,
    )
    requests.append(requested)
    present(requested.status(), follow, home, available=requested.available())
    if home_buffer is not None:
        home_button.configure(command=lambda: requested.toggle("home"))
    follow_button.configure(command=lambda: requested.toggle("follow"))
    follow_button.grid(row=8, column=0, columnspan=2, sticky="ew", pady=(8, 0))
    following.grid(row=9, column=0, columnspan=2, sticky="w")


window.bind("<KeyPress>", press)
window.bind("<KeyRelease>", keys.release)
window.bind("<FocusIn>", focus)
window.bind("<FocusOut>", focus)
window.protocol("WM_DELETE_WINDOW", close)
readings(intent())
window.after(50, pulse)
with Spinning(node):
    try:
        with suppress(KeyboardInterrupt, ExternalShutdownException):
            window.mainloop()
    finally:
        close()
