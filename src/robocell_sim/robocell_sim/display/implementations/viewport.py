"""MuJoCo viewer controls."""

from __future__ import annotations

from contextlib import contextmanager
from typing import TYPE_CHECKING

import mujoco
import mujoco.viewer

from robocell_sim.display.implementations.control.toggled import Toggled

if TYPE_CHECKING:
    from argparse import Namespace
    from collections.abc import Generator
    from threading import Event


@contextmanager
def viewport(
    data: mujoco.MjData,
    options: Namespace,
    pause: Event,
) -> Generator[mujoco.viewer.Handle | None]:
    """Bind the workshop controls for the lifetime of the passive viewer."""
    if options.headless == "true":
        yield None
        return
    key = Toggled({ord(" "): pause})
    with mujoco.viewer.launch_passive(
        data.model, data, key_callback=key
    ) as viewer:
        if options.interactive_rgbd == "true":
            viewer.user_scn.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False
            viewer.user_scn.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = False
            viewer.sync()
        yield viewer
