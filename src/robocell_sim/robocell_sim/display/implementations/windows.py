"""Optional workshop windows owned by the simulator."""

from __future__ import annotations

from contextlib import ExitStack, contextmanager
from dataclasses import dataclass
from typing import TYPE_CHECKING, TypeVar, final

from robocell_sim.display.implementations.camera.screen import Screen
from robocell_sim.display.implementations.route.window import Window

if TYPE_CHECKING:
    from argparse import Namespace
    from collections.abc import Generator
    from multiprocessing.context import ForkContext, SpawnContext
    from multiprocessing.process import BaseProcess
    from multiprocessing.queues import Queue

    import mujoco

    from robocell_sim.display.interfaces.route import Route
    from robocell_sim.display.interfaces.video import Video

    Views = tuple[tuple[Route, ...], tuple[Video, ...]]


_T = TypeVar("_T")


@final
@dataclass(frozen=True)
class _Close:
    """Bound the lifetime of a preview process."""

    _process: BaseProcess

    def __call__(self) -> None:
        """Escalate termination when the preview stops responding."""
        if self._process.is_alive():
            self._process.terminate()
            self._process.join(timeout=2)
        if self._process.is_alive():
            self._process.kill()
            self._process.join(timeout=2)
        self._process.close()


@final
@dataclass(frozen=True)
class _Channel:
    """A message queue owned by the simulation."""

    _context: ForkContext | SpawnContext
    _resources: ExitStack

    def __call__(self, size: int = 0) -> Queue[_T]:
        """Retire the queue without waiting for undelivered frames."""
        messages: Queue[_T] = self._context.Queue(size)
        self._resources.callback(messages.close)
        messages.cancel_join_thread()
        return messages


@final
@dataclass(frozen=True)
class Windows:
    """Preview processes started before ROS."""

    _options: Namespace
    _model: mujoco.MjModel
    _color: tuple[int, int]
    _context: ForkContext | SpawnContext

    @contextmanager
    def __call__(self) -> Generator[Views]:
        """Start selected windows and retire their queues on exit."""
        with ExitStack() as resources:
            channel = _Channel(self._context, resources)
            routes = (
                (Window(channel()),) if self._options.route == "true" else ()
            )
            cameras = (
                (Screen(channel(2), self._model, "camera_rgb", self._color),)
                if self._options.camera == "true"
                else ()
            )
            for view in (*routes, *cameras):
                process = self._context.Process(target=view.show, daemon=True)
                process.start()
                resources.callback(_Close(process))
            yield routes, cameras
