"""RGB-D camera rendered and published outside the physics thread."""

import logging
import queue
import threading
import time
from collections.abc import Generator, Iterator
from contextlib import AbstractContextManager, closing, contextmanager, suppress
from dataclasses import dataclass
from typing import Protocol, Self, final, override

import mujoco
import numpy as np
import numpy.typing as npt

from robocell_sim.hardware.implementations.camera.paired import Paired
from robocell_sim.hardware.implementations.camera.rendered import Rendered
from robocell_sim.hardware.interfaces.intrinsics import Intrinsics
from robocell_sim.hardware.interfaces.report import Report
from robocell_sim.ros.implementations.camera.calibrated import Calibrated
from robocell_sim.ros.implementations.camera.filmed import Filmed
from robocell_sim.ros.interfaces.topic import Topic

Snapshot = tuple[
    float,
    float,
    npt.NDArray[np.float64],
    npt.NDArray[np.float64],
    npt.NDArray[np.float64],
    npt.NDArray[np.float64],
]
_Size = tuple[int, int]
_Calibration = tuple[tuple[Intrinsics, Topic, str], ...]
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

    def __call__(
        self, frames: _Delivery, contexts: tuple[mujoco.Renderer, ...]
    ) -> None:
        """Publish snapshots until the simulation releases the stream."""
        for context in contexts:
            context.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False
            context.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = False
        step = self._data.model.opt.timestep
        period = round(self._period / step) * step
        statistics = _Statistics()
        for snapshot in frames:
            statistics = statistics.record(snapshot, period)
            self.render(snapshot)
        statistics.report()


class _Camera(Report, Protocol):
    """A stream bound to the rendering thread's lifetime."""

    def period(self) -> float: ...
    def streaming(
        self, *, timeout: float = 5.0
    ) -> AbstractContextManager[Self]: ...
    def stop(self, worker: threading.Thread, timeout: float) -> None: ...
    def show(self) -> None: ...


@final
@dataclass(frozen=True)
class Streamed(_Camera):
    """Render the newest simulation snapshot in a worker of its own."""

    _data: mujoco.MjData
    _frames: _Frames
    _images: tuple[tuple[_Size, _Size], tuple[Topic, Topic]]
    _settings: tuple[_Calibration, bool] = ((), False)

    @override
    def period(self) -> float:
        """Return the requested interval between simulated RGB-D captures."""
        return 0.068 if self._settings[1] else 1 / 30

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
    @contextmanager
    def streaming(self, *, timeout: float = 5.0) -> Generator[Self]:
        """Run the renderer until the simulation releases this resource."""
        worker = threading.Thread(target=self.show, daemon=True)
        worker.start()
        try:
            yield self
        finally:
            self.stop(worker, timeout)

    @override
    def stop(self, worker: threading.Thread, timeout: float) -> None:
        """Bound the wait for the renderer to release its context."""
        _Snapshots(self._frames).offer(())
        worker.join(timeout=timeout)
        if worker.is_alive():
            message = "Camera thread did not stop before ROS shutdown"
            raise RuntimeError(message)

    @override
    def show(self) -> None:
        """Render snapshots with OpenGL resources local to this thread."""
        data = mujoco.MjData(self._data.model)
        (color, depth), topics = self._images
        calibration, interactive = self._settings
        with (
            closing(
                mujoco.Renderer(data.model, color[1], color[0])
            ) as renderer,
            closing(mujoco.Renderer(data.model, depth[1], depth[0])) as sensor,
        ):
            images = Filmed(
                data,
                Paired(Rendered(renderer, data, "camera_rgb"), sensor, data),
                *topics,
            )
            reports = tuple(
                Calibrated(data, lens, size, (topic, frame))
                for size, (lens, topic, frame) in zip(
                    (color, depth), calibration, strict=False
                )
            )
            _Sequence(data, (images, *reports), self.period())(
                _Snapshots(self._frames),
                (renderer, sensor) if interactive else (),
            )
