"""The emulated lidar and the lifetime of its serial endpoint."""

from __future__ import annotations

import logging
import os
import pty
import queue
import termios
import time
import tty
from contextlib import ExitStack, contextmanager
from typing import TYPE_CHECKING

from robocell_sim.hardware.implementations.lidar.directed import Directed
from robocell_sim.hardware.implementations.lidar.rplidar import Rplidar
from robocell_sim.hardware.implementations.lidar.serving import Serving
from robocell_sim.hardware.implementations.uart.named import Named
from robocell_sim.hardware.implementations.uart.terminal import Terminal

if TYPE_CHECKING:
    from collections.abc import Generator
    from pathlib import Path

    import mujoco

    from robocell_sim.hardware.interfaces.device import Device
    from robocell_sim.hardware.interfaces.report import Report


def _configure(master: int, slave: int) -> None:
    tty.setraw(slave)
    attributes = termios.tcgetattr(slave)
    attributes[4:6] = [termios.B115200, termios.B115200]
    termios.tcsetattr(slave, termios.TCSANOW, attributes)
    os.set_blocking(master, False)


@contextmanager
def serial(
    path: Path,
    data: mujoco.MjData,
    reach: tuple[float, float],
) -> Generator[Report]:
    """Keep both ends open while the physics thread services the lidar."""
    master, slave = pty.openpty()
    with ExitStack() as resources:
        resources.callback(os.close, master)
        resources.callback(os.close, slave)
        _configure(master, slave)
        resources.enter_context(Named(path, os.ttyname(slave)).binding())
        logging.getLogger("robocell").info(
            "RPLIDAR A1 standard SCAN is available on %s at 115200 baud",
            os.ttyname(slave),
        )
        yield _service(master, data, reach)


def _service(
    master: int,
    data: mujoco.MjData,
    reach: tuple[float, float],
) -> Report:
    state: queue.SimpleQueue[tuple[Device, bytes, float]] = queue.SimpleQueue()
    state.put(
        (
            Rplidar(
                Directed(data, "base_scan", reach),
                (False, 0.0, 0),
                (b"", data.time),
            ),
            b"",
            time.monotonic(),
        )
    )
    return Serving(data, Terminal(master), state, 65536)
