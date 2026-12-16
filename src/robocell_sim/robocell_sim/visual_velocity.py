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


def fresh(age: float) -> bool:
    """Bound the age of both visual measurements and retained slip evidence."""
    return 0 <= age <= 0.65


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


def confirmed(wheel: Velocity, evidence: Sequence[Velocity]) -> bool:
    """Require two stops that still describe the current motion."""
    return len(evidence) == 2 and all(
        fresh(wheel.stamp - visual.stamp) and stopped(wheel, visual)
        for visual in evidence
    )


def slip(
    history: Sequence[Velocity], evidence: tuple[Velocity, ...], visual: Velocity
) -> tuple[Velocity, ...]:
    """Pair a capture with the last wheel sample and retain consecutive stops."""
    wheel = next(
        (sample for sample in reversed(history) if sample.stamp <= visual.stamp),
        None,
    )
    if wheel is None or visual.stamp - wheel.stamp >= 0.05:
        return ()
    recent = tuple(item for item in evidence if fresh(visual.stamp - item.stamp))
    if stopped(wheel, visual):
        return (*recent[-1:], visual)
    if confirmed(wheel, recent) and stopped(wheel, visual, limit=wheel.forward / 2):
        return recent
    return ()


def wheel_variance(wheel: Velocity, evidence: Sequence[Velocity]) -> float:
    """Restore ordinary wheel weight as soon as recent slip evidence expires."""
    if confirmed(wheel, evidence):
        return max(wheel.variance, 1.0)
    return wheel.variance
