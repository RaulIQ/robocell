"""The transfer slot publishes complete, stamped copies of camera arrays."""

import struct
from pathlib import Path

import numpy as np
from hamcrest import assert_that, equal_to

from docs.mapping.transfer.slot import mapped


def test_a_reused_camera_array_cannot_change_a_published_slot(tmp_path: Path) -> None:
    path = tmp_path / "image"
    path.write_bytes(bytes(20))
    pixels = np.arange(6, dtype="<u2").reshape((2, 3))
    with mapped(path) as slot:
        slot.write(701, pixels)
        pixels.fill(0)
    assert_that(
        path.read_bytes(), equal_to(struct.pack("<Q6H", 701, *range(6))),
        "reusing the renderer buffer changed published depth",
    )
