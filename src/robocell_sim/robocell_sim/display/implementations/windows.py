"""Optional workshop windows owned by the simulator."""

from __future__ import annotations

from contextlib import ExitStack, contextmanager
from dataclasses import dataclass
from typing import TYPE_CHECKING, TypeVar, final

from robocell_sim.display.implementations.camera.screen import Screen
from robocell_sim.display.implementations.lidar.polar import Polar
from robocell_sim.display.implementations.maps.survey import Survey
from robocell_sim.display.implementations.route.window import Window

if TYPE_CHECKING:
    from argparse import Namespace
    from collections.abc import Generator
    from multiprocessing.context import BaseContext
    from multiprocessing.process import BaseProcess
    from multiprocessing.queues import Queue

    import mujoco

    from robocell_sim.display.interfaces.atlas import Atlas
    from robocell_sim.display.interfaces.radar import Radar
    from robocell_sim.display.interfaces.route import Route
    from robocell_sim.display.interfaces.video import Video


_T = TypeVar("_T")


@final
@dataclass(frozen=True)
class Windows:
    """Destinations for the enabled simulation previews."""

    route: Route | None
    camera: Video | None
    radar: Radar | None
    atlas: Atlas | None


def _close(process: BaseProcess) -> None:
    if process.is_alive():
        process.terminate()
        process.join(timeout=2)
    if process.is_alive():
        process.kill()
        process.join(timeout=2)
    process.close()


@contextmanager
def windows(
    options: Namespace,
    model: mujoco.MjModel,
    color: tuple[int, int],
    context: BaseContext,
) -> Generator[Windows]:
    """Start selected windows before ROS and retire their queues on exit."""
    lidar = options.scan_source == "lidar"
    with ExitStack() as resources:

        def channel(size: int = 0) -> Queue[_T]:
            messages: Queue[_T] = context.Queue(size)
            resources.callback(messages.close)
            messages.cancel_join_thread()
            return messages

        views = Windows(
            Window(channel()) if options.route == "true" else None,
            Screen(channel(2), model, "camera_rgb", color)
            if options.camera == "true"
            else None,
            Polar(channel(2), options.lidar_range_max)
            if lidar and options.radar == "true"
            else None,
            Survey(channel()) if lidar and options.survey == "true" else None,
        )
        _start(views, resources, context)
        yield views


def _start(views: Windows, resources: ExitStack, context: BaseContext) -> None:
    for view in (views.route, views.camera, views.radar, views.atlas):
        if view is not None:
            process = context.Process(target=view.show, daemon=True)
            process.start()
            resources.callback(_close, process)
