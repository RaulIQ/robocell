"""Speed and stop buttons for the control panel."""

from collections.abc import Callable
from dataclasses import dataclass
from functools import partial
from tkinter import ttk
from typing import final

from robocell_sim.display.interfaces.keys import Keys


@final
@dataclass(frozen=True)
class Buttons:
    """Manual controls on the drive panel."""

    _frame: ttk.Frame

    def __call__(self, keys: Keys, stop: Callable[[], None]) -> None:
        """Install the manual speed and stop controls."""
        for column, shortcuts in enumerate((("x", "w"), ("c", "e"))):
            buttons = ttk.Frame(self._frame)
            buttons.grid(row=4, column=column, sticky="w", pady=(0, 16))
            for offset, key in enumerate(shortcuts):
                ttk.Button(
                    buttons,
                    text=f"{'-' if offset == 0 else '+'}  {key}",
                    command=partial(keys.adjust, key),
                ).grid(row=0, column=offset, padx=(0, 6))
        ttk.Button(
            self._frame, text="STOP · Esc / Space / k", command=stop
        ).grid(row=5, column=0, columnspan=2, sticky="ew")
