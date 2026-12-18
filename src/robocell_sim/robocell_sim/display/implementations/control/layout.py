"""Build the control widgets and connect them to input commands."""

import tkinter as tk
from dataclasses import dataclass
from tkinter import ttk
from typing import final


@final
@dataclass(frozen=True)
class _Style:
    """Control panel window and theme."""

    _window: tk.Tk

    def __call__(self) -> None:
        """Configure the window and its widgets."""
        self._window.resizable(width=False, height=False)
        self._window.configure(background="#eff3f5")
        theme = ttk.Style(self._window)
        theme.theme_use("clam")
        theme.configure("TFrame", background="#eff3f5")
        theme.configure("TLabel", background="#eff3f5", foreground="#183444")
        theme.configure("Title.TLabel", font=("TkDefaultFont", 20, "bold"))
        theme.configure("Speed.TLabel", font=("TkDefaultFont", 17, "bold"))
        theme.configure("TButton", padding=(12, 8))


@final
@dataclass(frozen=True)
class _Displays:
    """Readouts for linear and angular speed and panel status."""

    _frame: ttk.Frame

    def __call__(self) -> tuple[ttk.Label, ttk.Label, ttk.Label]:
        """Build the speed and status displays."""
        linear = ttk.Label(self._frame, style="Speed.TLabel")
        linear.grid(row=2, column=0, sticky="w", padx=(0, 28))
        angular = ttk.Label(self._frame, style="Speed.TLabel")
        angular.grid(row=2, column=1, sticky="w")
        ttk.Label(self._frame, text="Linear · w / x · ±0.01 m/s").grid(
            row=3, column=0, sticky="w", pady=(4, 16)
        )
        ttk.Label(self._frame, text="Angular · e / c · ±0.1 rad/s").grid(
            row=3, column=1, sticky="w", pady=(4, 16)
        )
        status = ttk.Label(
            self._frame, text="Click this window to take control"
        )
        status.grid(row=6, column=0, columnspan=2, sticky="w", pady=(16, 0))
        return linear, angular, status


@final
@dataclass(frozen=True)
class Layout:
    """Arrange the widgets in a control panel window."""

    _window: tk.Tk

    def __call__(self) -> tuple[ttk.Frame, ttk.Label, ttk.Label, ttk.Label]:
        """Create the driving layout and return its displays."""
        self._window.title("Robocell control")
        _Style(self._window)()
        frame = ttk.Frame(self._window, padding=24)
        frame.grid()
        ttk.Label(frame, text="Robocell", style="Title.TLabel").grid(
            row=0, column=0, columnspan=2, sticky="w"
        )
        ttk.Label(frame, text="Hold arrows to drive · release to stop").grid(
            row=1, column=0, columnspan=2, sticky="w", pady=(4, 20)
        )
        return frame, *_Displays(frame)()
