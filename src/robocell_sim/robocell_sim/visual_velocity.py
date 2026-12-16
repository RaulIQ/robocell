"""Validate visual motion and adjust confidence in slipping wheels."""

from collections.abc import Sequence
from dataclasses import dataclass
from math import isfinite
from typing import final


@final
@dataclass(frozen=True)
class Velocity:
    """Longitudinal and angular motion measured at one sensor timestamp."""

    stamp: float
    forward: float
    yaw: float
    variance: float


def trusted(visual: Velocity, inliers: int, lost: bool) -> bool:
    """Accept bounded velocity from a successful visual registration."""
    return (
        not lost
        and inliers >= 20
        and isfinite(visual.forward)
        and abs(visual.forward) <= 0.6
        and isfinite(visual.yaw)
        and 0 < visual.variance <= 0.005
    )


def stopped(wheel: Velocity, visual: Velocity, *, limit: float = 0.04) -> bool:
    """Detect straight wheel travel with visual speed below the given limit."""
    return (
        wheel.forward >= 0.1
        and abs(wheel.yaw) < 0.2
        and abs(visual.forward) < limit
        and abs(visual.yaw) < 0.2
    )


def wheel_variance(wheel: Velocity, evidence: Sequence[Velocity]) -> float:
    """Restore ordinary wheel weight as soon as recent slip evidence expires."""
    if len(evidence) == 2 and all(
        0 <= wheel.stamp - visual.stamp <= 0.65 and stopped(wheel, visual)
        for visual in evidence
    ):
        return max(wheel.variance, 1.0)
    return wheel.variance
