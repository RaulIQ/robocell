"""MuJoCo viewer controls."""

from __future__ import annotations

from contextlib import contextmanager
from typing import TYPE_CHECKING

import mujoco
import mujoco.viewer

from robocell_sim.display.implementations.control.toggled import Toggled

if TYPE_CHECKING:
    from argparse import Namespace
    from collections.abc import Callable, Generator
    from threading import Event


@contextmanager
def viewport(
    data: mujoco.MjData,
    options: Namespace,
    pause: Event,
) -> Generator[tuple[Callable[[], bool], Callable[[float], None]]]:
    """Bind the workshop controls for the lifetime of the passive viewer."""
    if options.headless == "true":
        yield (lambda: True), (lambda _now: None)
        return
    key = Toggled({ord(" "): pause})
    with mujoco.viewer.launch_passive(
        data.model, data, key_callback=key
    ) as viewer:
        yield (
            viewer.is_running,
            _refresh(viewer, interactive=options.interactive_rgbd == "true"),
        )


def _refresh(
    viewer: mujoco.viewer.Handle, *, interactive: bool
) -> Callable[[float], None]:
    deadline = 0.0
    if interactive:
        viewer.user_scn.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False
        viewer.user_scn.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = False
        viewer.sync()

    def refresh(now: float) -> None:
        nonlocal deadline
        if not interactive or now >= deadline:
            viewer.sync(state_only=interactive)
            deadline = now + 1 / 30

    return refresh
