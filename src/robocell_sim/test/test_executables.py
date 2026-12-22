"""Imports of ROS executables in fresh Python processes."""

import importlib
import logging
import multiprocessing
from dataclasses import dataclass
from multiprocessing.synchronize import Event
from typing import final

import pytest
import rclpy
from hamcrest import assert_that, equal_to
from rclpy.utilities import get_default_context, try_shutdown


@pytest.mark.parametrize("module", ["aruco", "gyro", "odometry"])
@pytest.mark.parametrize("active", [False, True], ids=["idle", "active"])
def test_import_cannot_take_over_ros(module: str, *, active: bool) -> None:
    """An import must return without creating a node or spinning ROS."""
    context = multiprocessing.get_context("spawn")
    returned = context.Event()
    process = context.Process(target=_Import(module, active, returned))
    process.start()
    process.join(timeout=10)
    if process.is_alive():
        process.kill()
        process.join(timeout=2)
    assert_that(
        (process.exitcode, returned.is_set()),
        equal_to((0, True)),
        f"importing {module} did not leave the caller in control of ROS",
    )


@final
@dataclass(frozen=True)
class _Import:
    """A caller that retains its original ROS context across an import."""

    _module: str
    _active: bool
    _returned: Event

    def __call__(self) -> None:
        """Forbid node construction and spinning even with ROS available."""
        logging.disable(logging.CRITICAL)
        if self._active:
            rclpy.init()
        context = get_default_context()
        for name in ("node.Node.__init__", "create_node", "spin", "spin_once"):
            pytest.MonkeyPatch().setattr(f"rclpy.{name}", pytest.fail)
        importlib.import_module(f"robocell_sim.{self._module}")
        if get_default_context() is context and context.ok() == self._active:
            self._returned.set()
        try_shutdown()
