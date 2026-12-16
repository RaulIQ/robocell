"""Lifetime and communication of the simulator's lidar terminal."""

import os
import select
import termios
import time
from pathlib import Path

import mujoco
from hamcrest import assert_that, equal_to
from robocell_sim.hardware.implementations.lidar.serial import serial


def test_serial_exposes_a_raw_a1_until_the_session_ends(tmp_path: Path) -> None:
    """Ask the actual terminal for a scan without advancing physics."""
    path = tmp_path / "lidar"
    data = mujoco.MjData(mujoco.MjModel.from_xml_string("<mujoco/>"))
    with (
        serial(path, data, (0.15, 5.37)) as service,
        path.open("r+b", buffering=0) as port,
    ):
        speeds = termios.tcgetattr(port)[4:6]
        port.write(bytes.fromhex("A5 20"))
        response = b""
        deadline = time.monotonic() + 0.5
        while len(response) < 7 and time.monotonic() < deadline:
            service.publish()
            readable, _, _ = select.select([port], [], [], 0.002)
            if readable:
                response += os.read(port.fileno(), 7 - len(response))
    assert_that(
        (speeds, response, path.is_symlink()),
        equal_to(
            (
                [termios.B115200] * 2,
                bytes.fromhex("A5 5A 05 00 00 40 81"),
                False,
            )
        ),
        "the lidar did not answer at 115200 baud or left a stale terminal",
    )
