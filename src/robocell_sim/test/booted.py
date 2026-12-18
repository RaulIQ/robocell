"""A bounded simulator run with real physics and queues, without GUI."""

import contextlib
import logging
import multiprocessing
import multiprocessing.context
import multiprocessing.process
import multiprocessing.queues
import os
import runpy
import secrets
import sys
from collections.abc import Callable
from dataclasses import dataclass
from functools import partial
from pathlib import Path
from types import SimpleNamespace
from typing import final, override

import mujoco
import mujoco.viewer
import pytest
import rclpy
from rclpy.utilities import get_default_context

from test.boot import Boot


@final
@dataclass(frozen=True)
class Booted(Boot):
    """Startup with intercepted forks and one viewer frame."""

    _flags: tuple[str, ...]
    _directory: Path
    _patch: pytest.MonkeyPatch

    @override
    def events(self) -> tuple[int, list[bool], list[int]]:
        queues: list[multiprocessing.queues.Queue[object]] = []
        starts: list[bool] = []
        self.queues(multiprocessing.get_context("fork"), queues)
        self.processes(starts)
        self.viewer()
        self.environment()
        runpy.run_path(
            str(Path(__file__).parents[1] / "robocell_sim/main.py"),
            run_name="__main__",
        )
        return (len(queues), starts, [queue.qsize() for queue in queues])

    @override
    def queues(
        self,
        context: multiprocessing.context.BaseContext,
        queues: list[multiprocessing.queues.Queue[object]],
    ) -> None:
        """Record allocated queues while keeping their real storage."""
        self._patch.setattr(
            context, "Queue", _Allocated(context.Queue, queues.append)
        )

    @override
    def processes(self, starts: list[bool]) -> None:
        """Observe GUI forks at the process boundary."""
        self._patch.setattr(
            multiprocessing.process.BaseProcess, "start", _Start(starts.append)
        )
        self._patch.setattr(
            rclpy, "init", partial(rclpy.init, domain_id=secrets.randbelow(102))
        )

    @override
    def viewer(self) -> None:
        """Supply a real scene with a single frame and no GUI."""
        self._patch.setattr(
            mujoco.viewer,
            "launch_passive",
            lambda model, _data, **_keywords: contextlib.nullcontext(
                SimpleNamespace(
                    user_scn=mujoco.MjvScene(model, 1000),
                    is_running=iter((True, False)).__next__,
                    lock=contextlib.nullcontext,
                    sync={}.update,
                )
            ),
        )

    @override
    def environment(self) -> None:
        """Build a temporary ament index pointing at real package resources."""
        index = self._directory / "share/ament_index/resource_index/packages"
        index.mkdir(parents=True)
        (index / "robocell_sim").touch()
        (self._directory / "share/robocell_sim").symlink_to(
            Path(__file__).parents[1], target_is_directory=True
        )
        self._patch.setenv(
            "AMENT_PREFIX_PATH",
            f"{self._directory}:{os.environ.get('AMENT_PREFIX_PATH', '')}",
        )
        self._patch.setattr(logging.root.manager, "disable", logging.CRITICAL)
        self._patch.setattr(
            sys,
            "argv",
            [
                "main.py",
                *self._flags,
            ],
        )


@final
@dataclass(frozen=True)
class _Allocated:
    """Real window queues recorded at allocation time."""

    _origin: Callable[[int], multiprocessing.queues.Queue[object]]
    _record: Callable[[multiprocessing.queues.Queue[object]], None]

    def __call__(
        self, maxsize: int = 0
    ) -> multiprocessing.queues.Queue[object]:
        """Keep the original queue available for observation."""
        queue = self._origin(maxsize)
        self._record(queue)
        return queue


@final
@dataclass(frozen=True)
class _Start:
    """ROS initialization state at the point of each window fork."""

    _record: Callable[[bool], None]

    def __call__(self) -> None:
        """Observe the start without launching a GUI."""
        self._record(get_default_context().ok())
