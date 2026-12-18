"""Tests for the panel stop command with real Tk event types."""

import tkinter as tk
from queue import SimpleQueue
from threading import Event

from hamcrest import assert_that, equal_to
from robocell_sim.display.implementations.control.intent import Intent
from robocell_sim.display.implementations.control.keyboard import Keyboard
from robocell_sim.robot.implementations.command.held import Held


def test_keyboard_stop_publishes_zero_velocity() -> None:
    """The stop control relinquishes held motion before publishing."""
    commands: SimpleQueue[Held] = SimpleQueue()
    commands.put(Held(frozenset(), frozenset(), 0.17, 0.9).press("Up"))
    motion: list[tuple[float, float]] = []
    Keyboard(
        tk.Tk(useTk=False),
        commands,
        (Event(), {}),
        lambda: motion.append(Intent(commands)().velocity()),
    ).stop()
    assert_that(
        motion,
        equal_to([(0.0, 0.0)]),
        "the stop command did not publish zero velocity",
    )


def focused(window: tk.Tk, motion: list[tuple[float, float]]) -> Keyboard:
    """Hold forward on a focused panel."""
    commands: SimpleQueue[Held] = SimpleQueue()
    commands.put(Held(frozenset(), frozenset(), 0.13, 0.82).press("Up"))
    focus = Event()
    focus.set()
    return Keyboard(
        window,
        commands,
        (focus, {}),
        lambda: motion.append(Intent(commands)().velocity()),
    )


def up() -> "tk.Event[tk.Misc]":
    """Create a forward arrow event."""
    event: tk.Event[tk.Misc] = tk.Event()
    event.keysym = "Up"
    return event


def test_a_repeat_cannot_release_the_held_key_before_idle() -> None:
    """Only a genuine release can stop motion at the next idle event."""
    window = tk.Tk(useTk=False)
    motion: list[tuple[float, float]] = []
    keyboard = focused(window, motion)
    keyboard.release(up())
    keyboard.press(up())
    window.update_idletasks()
    keyboard.release(up())
    window.update_idletasks()
    assert_that(
        motion,
        equal_to([(0.13, 0.0), (0.0, 0.0)]),
        "key repeat did not preserve motion until the real release",
    )
