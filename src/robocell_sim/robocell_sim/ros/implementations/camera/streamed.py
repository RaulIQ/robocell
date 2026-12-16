"""RGB-D camera rendered and published outside the physics thread."""

import logging
import queue
import threading
import time
from collections.abc import Generator
from contextlib import closing, contextmanager, suppress
from dataclasses import dataclass
from typing import final, override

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


@final
@dataclass(frozen=True)
class Streamed(Report):
    """Render the newest simulation snapshot in a worker of its own."""

    _data: mujoco.MjData
    _frames: queue.Queue[Snapshot | None]
    _color: tuple[int, int]
    _depth: tuple[int, int]
    _topic: Topic
    _sensor: Topic
    _calibration: tuple[tuple[Intrinsics, Topic, str], ...] = ()
    _interactive: bool = False

    def period(self) -> float:
        """Return the requested interval between simulated RGB-D captures."""
        return 0.068 if self._interactive else 1 / 30

    @override
    def publish(self) -> None:
        self._offer(
            (
                self._data.time,
                time.monotonic(),
                self._data.qpos.copy(),
                self._data.qvel.copy(),
                self._data.mocap_pos.copy(),
                self._data.mocap_quat.copy(),
            )
        )

    @contextmanager
    def streaming(self, *, timeout: float = 5.0) -> Generator["Streamed"]:
        """Run the renderer until the simulation releases this resource."""
        worker = threading.Thread(target=self.show, daemon=True)
        worker.start()
        try:
            yield self
        finally:
            self._offer(None)
            worker.join(timeout=timeout)
            if worker.is_alive():
                message = "Camera thread did not stop before ROS shutdown"
                raise RuntimeError(message)

    def show(self) -> None:
        """Render snapshots with OpenGL resources local to this thread."""
        data = mujoco.MjData(self._data.model)
        with (
            closing(
                mujoco.Renderer(
                    self._data.model, self._color[1], self._color[0]
                )
            ) as renderer,
            closing(
                mujoco.Renderer(
                    self._data.model, self._depth[1], self._depth[0]
                )
            ) as sensor,
        ):
            if self._interactive:
                for context in (renderer, sensor):
                    context.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False
                    context.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = False
            images = Filmed(
                data,
                Paired(Rendered(renderer, data, "camera_rgb"), sensor, data),
                self._topic,
                self._sensor,
            )
            calibration = tuple(
                Calibrated(data, lens, size, (topic, frame))
                for size, (lens, topic, frame) in zip(
                    (self._color, self._depth), self._calibration
                )
            )
            published = 0
            dropped = 0
            delayed = 0.0
            previous = None
            while (snapshot := self._frames.get()) is not None:
                stamp, captured, qpos, qvel, mocap_pos, mocap_quat = snapshot
                data.time = stamp
                data.qpos[:] = qpos
                data.qvel[:] = qvel
                data.mocap_pos[:] = mocap_pos
                data.mocap_quat[:] = mocap_quat
                delayed = max(delayed, time.monotonic() - captured)
                if previous is not None:
                    dropped += max(
                        0,
                        round(
                            (stamp - previous)
                            / (
                                round(self.period() / data.model.opt.timestep)
                                * data.model.opt.timestep
                            )
                        )
                        - 1,
                    )
                previous = stamp
                mujoco.mj_forward(data.model, data)
                images.publish()
                for report in calibration:
                    report.publish()
                published += 1
            if published:
                logging.getLogger("robocell.camera").info(
                    "Camera published %d RGB-D pairs and dropped %d queued "
                    "frames; maximum queue delay was %.1f ms",
                    published,
                    dropped,
                    delayed * 1000,
                )

    def _offer(self, snapshot: Snapshot | None) -> None:
        while True:
            try:
                self._frames.put_nowait(snapshot)
                return
            except queue.Full:
                with suppress(queue.Empty):
                    self._frames.get_nowait()
