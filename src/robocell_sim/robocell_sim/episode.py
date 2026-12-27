"""Public measurements delivered by a corner experiment."""

from typing import Protocol

Pose = tuple[float, float, float]
Frame = tuple[()] | tuple[float, tuple[()] | tuple[int, float, float]]
Reading = tuple[float, Pose, tuple[int, ...], Frame]


class Plant(Protocol):
    """Advance the robot between successive decision times."""

    def reset(self, seed: int, *, swap: bool) -> Reading:
        """Start a fresh trial at time zero."""
        ...

    def step(self, linear: float, angular: float) -> Reading:
        """Apply both velocities for one decision interval."""
        ...

    def close(self) -> None:
        """Release all resources owned by the trial."""
        ...
