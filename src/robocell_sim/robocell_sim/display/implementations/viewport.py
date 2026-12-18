"""MuJoCo viewer controls."""

from __future__ import annotations

from contextlib import contextmanager
from dataclasses import dataclass
from typing import TYPE_CHECKING, final

import mujoco
import mujoco.viewer

from robocell_sim.display.implementations.control.toggled import Toggled

if TYPE_CHECKING:
    from argparse import Namespace
    from collections.abc import Generator, Iterable, Iterator
    from threading import Event

    Frames = Iterable[tuple[float, float]]


@final
@dataclass(frozen=True)
class _Displayed:
    """Frame intervals available while the viewer is open."""

    _frames: Frames
    _viewer: mujoco.viewer.Handle
    _interactive: bool

    def __iter__(self) -> Iterator[float]:
        """Refresh after each frame, pacing interactive drawing at 30 Hz."""
        deadline = 0.0
        for now, elapsed in self._frames:
            if not self._viewer.is_running():
                break
            yield elapsed
            if not self._interactive or now >= deadline:
                self._viewer.sync(state_only=self._interactive)
                deadline = now + 1 / 30


@final
@dataclass(frozen=True)
class Viewport:
    """Viewer lifetime and pause controls for a simulation run."""

    _data: mujoco.MjData
    _options: Namespace
    _pause: Event

    @contextmanager
    def __call__(self, frames: Frames) -> Generator[Iterable[float]]:
        """Bind the workshop controls for the lifetime of the viewer."""
        if self._options.headless == "true":
            yield (elapsed for _, elapsed in frames)
        else:
            with mujoco.viewer.launch_passive(
                self._data.model,
                self._data,
                key_callback=Toggled({ord(" "): self._pause}),
            ) as viewer:
                yield _Visible(viewer)(
                    frames, interactive=self._options.interactive_rgbd == "true"
                )


@final
@dataclass(frozen=True)
class _Visible:
    """Passive rendering settings for the selected display profile."""

    _viewer: mujoco.viewer.Handle

    def __call__(self, frames: Frames, *, interactive: bool) -> _Displayed:
        """Reduce scene effects in the interactive profile."""
        if interactive:
            flags = self._viewer.user_scn.flags
            flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False
            flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = False
            self._viewer.sync()
        return _Displayed(frames, self._viewer, interactive)
