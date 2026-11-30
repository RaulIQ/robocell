"""IMU feedback from simulated sensors."""

from dataclasses import dataclass
from typing import final, override

import mujoco
from rclpy.time import Time

from robocell_sim.hardware.interfaces.imu import Imu
from robocell_sim.hardware.interfaces.report import Report
from robocell_sim.ros.implementations.imu.inertial import Inertial
from robocell_sim.ros.interfaces.topic import Topic
from robocell_sim.ros.messages import Header


@final
@dataclass(frozen=True)
class Sampled(Report):
    """Publish the noisy IMU reading at its simulated acquisition time."""

    _imu: Imu
    _data: mujoco.MjData
    _variances: tuple[float, float]
    _topic: Topic

    @override
    def publish(self) -> None:
        Inertial(
            self._imu,
            Header(
                stamp=Time(nanoseconds=round(self._data.time * 1e9)).to_msg(),
                frame_id="imu_link",
            ),
            self._variances,
            self._topic,
        ).publish()
