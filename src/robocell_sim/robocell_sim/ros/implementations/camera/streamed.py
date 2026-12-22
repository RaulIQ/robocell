"""RGB-D camera rendered and published outside the physics thread."""

import logging
import queue
import time
from collections.abc import Iterator
from contextlib import ExitStack, suppress
from dataclasses import dataclass
from functools import partial
from typing import Protocol, Self, final, override

import mujoco
import numpy as np
import numpy.typing as npt

from robocell_sim.hardware.interfaces.report import Report
from robocell_sim.ros.implementations.camera.capture import Capture
from robocell_sim.ros.implementations.clock.background import Background
from robocell_sim.ros.interfaces.lifetime import Lifetime
from robocell_sim.ros.interfaces.stream import Stream

Snapshot = tuple[
    float,
    float,
    npt.NDArray[np.float64],
    npt.NDArray[np.float64],
    npt.NDArray[np.float64],
    npt.NDArray[np.float64],
]
_Frames = queue.Queue[Snapshot | tuple[()]]


class _Delivery(Protocol):
    """Offer the newest snapshot without waiting for the camera."""

    def offer(self, snapshot: Snapshot | tuple[()]) -> None: ...
    def discard(self) -> None: ...
    def __iter__(self) -> Iterator[Snapshot]: ...


@final
@dataclass(frozen=True)
class _Snapshots(_Delivery):
    """Replace stale frames and end the stream on an empty tuple."""

    _frames: _Frames

    @override
    def offer(self, snapshot: Snapshot | tuple[()]) -> None:
        while True:
            try:
                self._frames.put_nowait(snapshot)
            except queue.Full:
                self.discard()
            else:
                return

    @override
    def discard(self) -> None:
        with suppress(queue.Empty):
            self._frames.get_nowait()

    @override
    def __iter__(self) -> Iterator[Snapshot]:
        while True:
            try:
                snapshot = self._frames.get(timeout=1)
            except queue.Empty:
                continue
            if not snapshot:
                return
            yield snapshot


class _Accounting(Protocol):
    """Queue latency and dropped frames measured in simulation steps."""

    def record(self, snapshot: Snapshot, period: float) -> "_Statistics": ...
    def report(self) -> None: ...


@final
@dataclass(frozen=True)
class _Statistics(_Accounting):
    """Count complete RGB-D pairs against the configured frame interval."""

    _published: int = 0
    _dropped: int = 0
    _delay: float = 0.0
    _previous: float = 0.0

    @override
    def record(self, snapshot: Snapshot, period: float) -> "_Statistics":
        stamp, captured = snapshot[:2]
        dropped = 0
        if self._published:
            dropped = max(0, round((stamp - self._previous) / period) - 1)
        return _Statistics(
            self._published + 1,
            self._dropped + dropped,
            max(self._delay, time.monotonic() - captured),
            stamp,
        )

    @override
    def report(self) -> None:
        if self._published:
            logging.getLogger("robocell.camera").info(
                "Camera published %d RGB-D pairs and dropped %d queued "
                "frames with maximum queue delay %.1f ms",
                self._published,
                self._dropped,
                self._delay * 1000,
            )


class _Rendering(Protocol):
    """Render a sequence of synchronized camera observations."""

    def render(self, snapshot: Snapshot) -> None: ...


@final
@dataclass(frozen=True)
class _Sequence(_Rendering):
    """Update an independent simulation state in the rendering thread."""

    _data: mujoco.MjData
    _reports: tuple[Report, ...]
    _period: float

    @override
    def render(self, snapshot: Snapshot) -> None:
        stamp, _, qpos, qvel, position, rotation = snapshot
        self._data.time = stamp
        self._data.qpos[:] = qpos
        self._data.qvel[:] = qvel
        self._data.mocap_pos[:] = position
        self._data.mocap_quat[:] = rotation
        mujoco.mj_forward(self._data.model, self._data)
        for report in self._reports:
            report.publish()

    def __call__(self, frames: _Delivery) -> None:
        """Publish snapshots until the simulation releases the stream."""
        step = self._data.model.opt.timestep
        period = round(self._period / step) * step
        statistics = _Statistics()
        for snapshot in frames:
            statistics = statistics.record(snapshot, period)
            self.render(snapshot)
        statistics.report()


@final
@dataclass(frozen=True)
class Streamed(Stream):
    """Render the newest simulation snapshot in a worker of its own."""

    _data: mujoco.MjData
    _frames: _Frames
    _capture: Capture
    _interactive: bool

    @override
    def period(self) -> float:
        """Return the requested interval between simulated RGB-D captures."""
        return 0.068 if self._interactive else 1 / 30

    @override
    def publish(self) -> None:
        """Freeze a complete scene before the next physics step."""
        _Snapshots(self._frames).offer(
            (
                self._data.time,
                time.monotonic(),
                self._data.qpos.copy(),
                self._data.qvel.copy(),
                self._data.mocap_pos.copy(),
                self._data.mocap_quat.copy(),
            )
        )

    @override
    def streaming(self, *, timeout: float = 5.0) -> Lifetime[Self]:
        """Monitor rendering until the simulation releases the stream."""
        return Background(
            self.show,
            partial(_Snapshots(self._frames).offer, ()),
            timeout,
            "Camera thread did not stop before ROS shutdown",
        )(self)

    @override
    def show(self) -> None:
        """Render snapshots with OpenGL resources local to this thread."""
        data = mujoco.MjData(self._data.model)
        with ExitStack() as resources:
            reports = self._capture(
                data, resources, interactive=self._interactive
            )
            _Sequence(data, reports, self.period())(_Snapshots(self._frames))
