"""One shared buffer per camera stream in the Linux benchmark."""

import fcntl
import mmap
import struct
from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import final

import numpy as np
import numpy.typing as npt


@final
@dataclass(frozen=True)
class Slot:
    """Hold the writer lock until the stamp and all pixels are in shared memory."""

    _descriptor: int
    _memory: mmap.mmap

    def write(self, stamp: int, pixels: npt.NDArray[np.uint8] | npt.NDArray[np.uint16]) -> None:
        with memoryview(pixels).cast("B") as source:
            fcntl.flock(self._descriptor, fcntl.LOCK_EX)
            try:
                self._memory[8:8 + len(source)] = source
                struct.pack_into("<Q", self._memory, 0, stamp)
            finally:
                fcntl.flock(self._descriptor, fcntl.LOCK_UN)


@contextmanager
def mapped(path: Path) -> Iterator[Slot]:
    """Keep the mapping and its lock descriptor open for the full trial."""
    with path.open("r+b") as stream, mmap.mmap(stream.fileno(), 0) as memory:
        yield Slot(stream.fileno(), memory)
