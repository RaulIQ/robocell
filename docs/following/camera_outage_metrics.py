"""Score sensor continuity and wheel confidence during a camera outage."""

from collections import defaultdict
from dataclasses import dataclass
from itertools import pairwise
from statistics import median
from typing import final


@final
@dataclass(frozen=True)
class Outage:
    """Bound a frame interruption and the following recovery observation."""

    name: str
    start: float
    end: float
    finish: float


@final
@dataclass(frozen=True)
class Reading:
    """Retain the sample time, receipt time and measured values of one message."""

    topic: str
    stamp: float
    received: float
    values: tuple[float, ...]


def measure(outage: Outage, readings: list[Reading]) -> dict[str, object]:
    """Require a real interruption, continued estimation and correct reacquisition."""
    topics: dict[str, list[Reading]] = defaultdict(list)
    for reading in readings:
        topics[reading.topic].append(reading)

    def window(topic: str, start: float, end: float) -> list[Reading]:
        return [reading for reading in topics[topic] if start <= reading.stamp < end]

    def wheel(start: float, end: float) -> list[tuple[Reading, bool]]:
        originals = {reading.stamp: reading.values[2] for reading in window("wheel", start, end)}
        return [
            (reading, reading.values[2] > originals[reading.stamp])
            for reading in window("relay", start, end)
            if reading.stamp in originals
        ]

    start, end, finish = outage.start, outage.end, outage.finish
    dropped = window("dropped", start, end)
    forwarded = window("forwarded", start, end)
    resumed = window("forwarded", end, end + 0.25)
    first = min((reading.stamp for reading in resumed), default=finish)
    visuals = [
        reading.received
        for reading in window("visual", first, finish)
        if reading.received >= first
    ]
    delay = min(visuals) - first if visuals else None
    stamps = [start, *sorted({reading.stamp for reading in window("ekf", start, end)}), end]
    gap = max(right - left for left, right in pairwise(stamps))
    truth = window("truth", start + 0.65, end)
    errors = []
    captures = {frame.stamp for frame in topics["forwarded"]}
    times = [frame.stamp for frame in window("visual", start - 0.75, finish)]
    if any(moment not in captures for moment in times):
        errors.append("visual velocity lost its RGB-D capture time")
    if any(right <= left for left, right in pairwise(times)):
        errors.append("visual timestamps did not increase")

    if not dropped or forwarded:
        errors.append("RGB-D frames were not continuously blocked")
    if not window("visual", start - 0.65, start):
        errors.append("visual velocity was missing before the outage")
    if any(start + 0.65 <= reading.received < end for reading in topics["visual"]):
        errors.append("visual velocity continued without fresh RGB-D frames")
    if delay is None or delay > 0.75:
        errors.append("valid visual velocity did not resume within 0.75 s of the first frame")
    if gap > 0.12:
        errors.append("EKF update gap exceeded 0.12 s")

    if outage.name == "pallet":
        before = wheel(start - 0.75, start)
        during = wheel(start + 0.7, end)
        after = wheel(end, finish)
        if (
            not truth
            or median(abs(reading.values[0]) for reading in truth) >= 0.04
            or not any(reading.values[0] > 0.18 for reading, _ in during)
            or not any(reading.stamp < start for reading in topics["pallet"])
        ):
            errors.append("the robot was not slipping against the pallet")
        if not any(downweighted for _, downweighted in before):
            errors.append("wheel downweighting was missing before the outage")
        if not during or any(downweighted for _, downweighted in during):
            errors.append("nominal wheel weight was not restored during the outage")
        if not any(downweighted for _, downweighted in after):
            errors.append("wheel downweighting did not return after reacquisition")
    else:
        turning = outage.name == "turn"
        if not truth or median(abs(reading.values[turning]) for reading in truth) < (
            0.20 if turning else 0.10
        ):
            errors.append("the intended motion was missing during the outage")
        after = wheel(end, finish)
        if not after:
            errors.append("wheel weight was missing after reacquisition")
        if any(downweighted for _, downweighted in after):
            motion = "turning" if turning else "straight travel"
            errors.append(f"{motion} was classified as wheel slip")

    return {
        "dropped_rgbd_frames": len(dropped),
        "visual_resume_delay_s": delay,
        "max_ekf_gap_s": gap,
        "failures": [f"{outage.name}: {error}" for error in errors],
    }
