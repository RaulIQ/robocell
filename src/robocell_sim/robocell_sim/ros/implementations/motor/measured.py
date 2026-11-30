"""Wheel feedback from simulated shafts."""

from dataclasses import dataclass
from typing import final, override

from robocell_sim.hardware.interfaces.report import Report
from robocell_sim.hardware.interfaces.shaft import Shaft
from robocell_sim.ros.implementations.motor.reported import Reported
from robocell_sim.ros.interfaces.topic import Topic


@final
@dataclass(frozen=True)
class Measured(Report):
    """Publish joint positions and velocities acquired during a physics step."""

    _shafts: tuple[Shaft, Shaft]
    _names: tuple[str, str]
    _topic: Topic

    @override
    def publish(self) -> None:
        left, right = self._shafts
        position, velocity, stamp = left.measurement()
        angle, speed, _ = right.measurement()
        Reported(
            (round(stamp * 1e9), (position, angle), (velocity, speed)),
            self._names,
            self._topic,
        ).publish()
