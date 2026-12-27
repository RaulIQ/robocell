"""One recovery episode, evaluated only from delivered measurements."""

from collections.abc import Mapping
from dataclasses import dataclass
from math import dist, remainder, tau
from operator import index
from typing import Protocol, final, override

import numpy as np
from numpy.typing import NDArray

from robocell_sim.episode import Frame, Plant, Pose, Reading

Action = NDArray[np.float32]
Observation = dict[str, Action | NDArray[np.int8] | NDArray[np.int32]]
Info = dict[str, bool]
Result = tuple[Observation, float, bool, bool, Info]
BOUNDS = (0.22, 0.8)
HORIZON = 80
_UNSEEN = -1
_CONFIRM = 2
_PROGRESS = 0.003
_Point = tuple[float, float]


@final
@dataclass(frozen=True)
class _Options:
    """Reject invalid experiments before resetting the plant."""

    _values: Mapping[str, int | bool]

    def __call__(self) -> tuple[int, bool]:
        limit = self._values.get("limit", HORIZON)
        swap = self._values.get("swap", False)
        message = "Expected a step limit of 1 to 80 and a boolean swap flag"
        try:
            steps = index(limit)
        except TypeError as error:
            raise ValueError(message) from error
        if (
            limit is not True
            and 1 <= steps <= HORIZON
            and (swap is True or swap is False)
            and self._values.keys() <= {"limit", "swap"}
        ):
            return steps, swap
        raise ValueError(message)


@final
@dataclass(frozen=True)
class _Velocity:
    """Reject malformed or out-of-range velocities before advancing time."""

    _action: Action

    def __call__(self) -> tuple[float, float]:
        action = self._action
        if (
            np.asarray(action) is action
            and action.shape == (2,)
            and action.dtype == np.float32
            and np.all(np.abs(action) <= np.array(BOUNDS, np.float32))
        ):
            return float(action[0]), float(action[1])
        message = "Expected two bounded float32 velocities"
        raise ValueError(message)


@final
@dataclass(frozen=True)
class _View:
    """Pack fresh samples and the age of the latest exposure."""

    _reading: Reading
    _capture: float

    def __call__(self) -> Observation:
        time, (x, y, yaw), cells, frame = self._reading
        detection = frame[1] if frame else ()
        identity, horizontal, vertical = detection or (-1, 0.0, 0.0)
        age = time - self._capture if self._capture >= 0 else -1
        return {
            "pose": np.array([x, y, remainder(yaw, tau)], np.float32),
            "position": np.array([horizontal, vertical], np.float32),
            "id": np.array([identity], np.int32),
            "frame": np.array([int(bool(frame)) + bool(detection)], np.int8),
            "map": np.array(cells, np.int8).reshape(80, 80),
            "time": np.array([time], np.float32),
            "age": np.array([age], np.float32),
        }


@final
@dataclass(frozen=True)
class _Track:
    """Require two sampled misses, then distinguish sight from pursuit."""

    _recovered: bool = False
    _misses: int = _UNSEEN
    _lost: bool = False
    _origin: tuple[_Point, _Point] | tuple[()] = ()

    def __call__(
        self,
        pose: Pose,
        frame: Frame,
    ) -> tuple["_Track", float, Info]:
        detection = frame[1] if frame else ()
        seen = bool(detection and detection[0] == 0)
        missing = bool(frame) and self._misses != _UNSEEN
        misses = 0 if seen else self._misses + int(missing)
        lost = self._lost or misses >= _CONFIRM
        origin = self._origin if seen or not frame else ()
        if lost and detection and seen and not origin:
            origin = (pose[:2], detection[1:])
        following = bool(seen and origin and _Approach(*origin)(pose))
        info = {
            "lost": lost,
            "recovered": self._recovered or bool(origin),
            "following": following,
        }
        return (
            _Track(info["recovered"], misses, lost, origin),
            float(bool(origin) and not self._recovered),
            info,
        )


@final
@dataclass(frozen=True)
class _Approach:
    """Measure robot progress toward the stationary point of reacquisition."""

    _start: _Point
    _goal: _Point

    def __call__(self, pose: Pose) -> bool:
        initial = dist(self._start, self._goal)
        return initial - dist(pose[:2], self._goal) >= _PROGRESS


class _Trial(Protocol):
    """Process a sequence of public observations."""

    def reset(
        self, seed: int, options: Mapping[str, int | bool]
    ) -> tuple["Episode", Observation, Info]: ...
    def step(self, action: Action) -> tuple["Episode", Result]: ...
    def close(self) -> "Episode": ...


@final
@dataclass(frozen=True)
class Episode(_Trial):
    """Evaluate one decision and carry its evidence to the next tick."""

    _plant: Plant
    _remaining: int = 0
    _capture: float = -1.0
    _track: _Track = _Track()

    @override
    def reset(
        self, seed: int, options: Mapping[str, int | bool]
    ) -> tuple["Episode", Observation, Info]:
        limit, swap = _Options(options)()
        reading = self._plant.reset(seed, swap=swap)
        _, pose, _, frame = reading
        track, _, info = _Track()(pose, frame)
        capture = frame[0] if frame else -1.0
        return (
            Episode(self._plant, limit, capture, track),
            _View(reading, capture)(),
            info,
        )

    @override
    def step(self, action: Action) -> tuple["Episode", Result]:
        if not self._remaining:
            message = "Reset the episode before stepping"
            raise RuntimeError(message)
        reading = self._plant.step(*_Velocity(action)())
        _, pose, _, frame = reading
        capture = frame[0] if frame else self._capture
        updated, reward, info = self._track(pose, frame)
        done = info["following"]
        remaining = 0 if done else self._remaining - 1
        return Episode(self._plant, remaining, capture, updated), (
            _View(reading, capture)(),
            reward,
            done,
            not remaining and not done,
            info,
        )

    @override
    def close(self) -> "Episode":
        self._plant.close()
        return Episode(self._plant)
