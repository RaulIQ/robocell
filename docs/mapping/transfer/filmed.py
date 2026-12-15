"""Timed replacement for Filmed in an isolated benchmark overlay."""

import atexit
import os
from contextlib import ExitStack
from dataclasses import dataclass
from pathlib import Path
from time import time_ns
from typing import final

import mujoco
import numpy as np
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import Header

from docs.mapping.transfer.slot import mapped
from robocell_sim.hardware.interfaces.camera import Camera
from robocell_sim.ros.interfaces.topic import Topic


@final
@dataclass(frozen=True)
class Filmed:
    """Time the original production operations at the renderer boundary."""

    _data: mujoco.MjData
    _camera: Camera
    _topic: Topic
    _depth: Topic

    def publish(self) -> None:
        picture, depth = self._camera.frame()
        rendered = time_ns()
        stamp = Time(nanoseconds=round(self._data.time * 1e9)).to_msg()
        start = time_ns()
        if slots:
            slots["rgb"].write(round(self._data.time * 1e9), picture)
            rgb = b""
        elif direct:
            rgb = b""
        else:
            rgb = picture.tobytes()
        copied = time_ns()
        color = Image(
            header=Header(stamp=stamp, frame_id="camera_rgb_optical_frame"),
            height=picture.shape[0], width=picture.shape[1], encoding="rgb8",
            step=picture.shape[1] * 3, data=rgb,
        )
        if direct:
            color.data.frombytes(np.ascontiguousarray(picture))
        built = time_ns()
        self._topic.publish(color)
        sent = time_ns()
        metric = np.rint(
            np.where((depth >= 0.450) & (depth <= 65.535), depth, 0) * 1000
        ).astype("<u2", order="C")
        converted = time_ns()
        if slots:
            slots["depth"].write(round(self._data.time * 1e9), metric)
            pixels = b""
        elif direct:
            pixels = b""
        else:
            pixels = metric.tobytes()
        packed = time_ns()
        distance = Image(
            header=Header(stamp=stamp, frame_id="camera_depth_optical_frame"),
            height=depth.shape[0], width=depth.shape[1], encoding="16UC1",
            step=depth.shape[1] * 2, data=pixels,
        )
        if direct:
            distance.data.frombytes(metric.view(np.uint8))
        ready = time_ns()
        self._depth.publish(distance)
        end = time_ns()
        print(round(self._data.time * 1e9), rendered, start, copied, built,
              sent, converted, packed, ready, end, file=log, flush=True)


resources = ExitStack()
atexit.register(resources.close)
log = resources.enter_context(open(os.environ["TRANSFER_LOG"], "w", encoding="ascii"))
slots = {}
direct = os.environ["TRANSFER_MODE"] in ("direct", "relay", "shm")
if os.environ["TRANSFER_MODE"] in ("shared", "composed"):
    for name in ("rgb", "depth"):
        slots[name] = resources.enter_context(mapped(Path(os.environ["TRANSFER_MEMORY"]) / name))
