"""A private Linux shared-memory ring for each simulator camera topic."""

import fcntl
import mmap
import os
import struct
import time
from collections.abc import Iterator
from contextlib import ExitStack, contextmanager
from copy import copy
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal, final

from rclpy.serialization import serialize_message

from robocell_sim.ros.interfaces.topic import Topic

_GENERATION = struct.Struct("<Q")
_RECORD = struct.Struct("<QII")
_SLOTS = 3
_METADATA = 4096


@final
@dataclass(frozen=True)
class Ring:
    """Commit a complete ROS envelope and its raw pixels in a single generation."""

    _descriptor: int
    _memory: mmap.mmap
    _capacity: int

    def publish(self, message: Any, /) -> None:
        clock = time.time_ns()
        envelope = copy(message)
        if self._capacity:
            envelope.data = b""
        metadata = serialize_message(envelope)
        pixels = memoryview(message.data) if self._capacity else memoryview(b"")
        if len(metadata) > _METADATA or len(pixels) > self._capacity:
            raise ValueError("Camera message exceeds the shared slot capacity")
        deadline = time.monotonic() + 0.1
        while True:
            try:
                fcntl.flock(self._descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
                break
            except BlockingIOError:
                if time.monotonic() >= deadline:
                    raise TimeoutError("Camera ring stayed locked for 100 ms") from None
                time.sleep(0.0001)
        try:
            generation = _GENERATION.unpack_from(self._memory)[0]
            stride = _RECORD.size + _METADATA + self._capacity
            offset = _GENERATION.size + generation % _SLOTS * stride
            _RECORD.pack_into(self._memory, offset, clock, len(metadata), len(pixels))
            start = offset + _RECORD.size
            split = start + len(metadata)
            self._memory[start:split] = metadata
            self._memory[split:split + len(pixels)] = pixels
            _GENERATION.pack_into(self._memory, 0, generation + 1)
        finally:
            fcntl.flock(self._descriptor, fcntl.LOCK_UN)


@contextmanager
def shared(path: Path, capacity: int) -> Iterator[Ring]:
    """Allocate three resident slots before handing the stream to the camera."""
    with path.open("x+b") as stream:
        stride = _RECORD.size + _METADATA + capacity
        os.posix_fallocate(stream.fileno(), 0, _GENERATION.size + _SLOTS * stride)
        with mmap.mmap(stream.fileno(), 0) as memory:
            yield Ring(stream.fileno(), memory, capacity)


@final
@dataclass(frozen=True)
class Shared:
    """Open the camera's four rings for the lifetime of the simulator."""

    _directory: Path
    _resources: ExitStack

    def picture(
        self, *, stream: Literal["rgb", "depth"] = "rgb", reliable: bool = False
    ) -> Topic:
        capacity = 1920 * 1080 * 3 if stream == "rgb" else 1280 * 720 * 2
        return self._resources.enter_context(shared(self._directory / stream, capacity))

    def calibration(self, *, stream: Literal["rgb", "depth"] = "rgb") -> Topic:
        return self._resources.enter_context(shared(self._directory / f"{stream}_info", 0))
