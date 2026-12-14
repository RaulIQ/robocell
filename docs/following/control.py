"""Measure frame delivery and infer velocity matches in a single follow run."""

import math
from dataclasses import dataclass
from typing import final

import numpy as np


@final
@dataclass(frozen=True)
class Event:
    """One DDS publication with an optional simulation stamp and planar values."""

    name: str
    wall: int
    stamp: int = -1
    x: float = 0.0
    z: float = 0.0


def cycles(events: list[Event]) -> list[tuple[Event, Event, Event]]:
    """Accept an adjacent score, Nav2 command and identical mux output in one tick."""
    stream = sorted(
        (event for event in events if event.name in {"score", "nav", "cmd"}),
        key=lambda event: event.wall,
    )
    return [
        (score, nav, cmd)
        for score, nav, cmd in zip(stream, stream[1:], stream[2:])
        if (score.name, nav.name, cmd.name) == ("score", "nav", "cmd")
        and score.wall < nav.wall < cmd.wall
        and cmd.wall - score.wall < 1e9 / 15
        and (nav.x, nav.z) == (cmd.x, cmd.z)
    ]


def delays(start: dict[int, int], end: dict[int, int]) -> list[float]:
    """Collect wall-clock delays for matching simulation stamps."""
    return [
        (wall - start[stamp]) / 1e6
        for stamp, wall in end.items()
        if stamp in start and start[stamp] <= wall
    ]


def measure(events: list[Event]) -> dict[str, float]:
    """Pair exact frame stamps before aggregating any command latencies."""
    frames = {event.stamp: event.wall for event in events if event.name == "rgb"}
    poses = {event.stamp: event.wall for event in events if event.name == "pose"}
    camera = {event.stamp: event for event in events if event.name == "camera"}
    angles = [math.degrees(math.atan2(abs(e.x), e.z)) for e in camera.values()]
    received = {event.stamp: event.wall for event in events if event.name == "received"}
    detections = {stamp: observation.wall for stamp, observation in camera.items()}
    durations = {
        "rgb_received": delays(frames, received),
        "received_camera": delays(received, detections),
        "rgb_camera": delays(frames, detections),
        "camera_pose": delays(detections, poses),
        "rgb_pose": delays(frames, poses),
    }
    matched = [
        (frames[score.stamp], poses[score.stamp], score.wall, nav.wall, cmd.wall)
        for score, nav, cmd in cycles(events)
        if score.stamp in frames
        and score.stamp in poses
        and frames[score.stamp] <= poses[score.stamp] <= score.wall
    ]
    commands = sum(e.name == "cmd" for e in events)
    metrics: dict[str, float] = {
        "rgb_frames": len(frames),
        "camera_observations": len(camera),
        "matched_poses": len(durations["rgb_pose"]),
        "scores": sum(e.name == "score" for e in events),
        "nav_commands": sum(e.name == "nav" for e in events),
        "commands": commands,
        "matched_commands": len(matched),
    }
    outages = []
    lost = 0
    for event in sorted(events, key=lambda event: event.wall):
        if event.name == "loss" and not lost:
            lost = event.wall
        if event.name == "camera" and lost:
            outages.append((event.wall - lost) / 1e6)
            lost = 0
    metrics["outages"] = len(outages) + int(bool(lost))
    metrics["reacquisitions"] = len(outages)
    if outages:
        metrics["reacquisition_ms"] = max(outages)
    if commands:
        metrics["command_coverage_pct"] = 100 * len(matched) / commands
    rendered = {event.stamp for event in events if event.name == "frame"}
    if rendered:
        metrics["rendered_frames"] = len(rendered)
        metrics["rgb_coverage_pct"] = (
            100 * len(rendered & frames.keys()) / len(rendered)
        )
        metrics["visibility_pct"] = 100 * len(rendered & camera.keys()) / len(rendered)
    if angles:
        metrics["centering_p95_deg"] = float(np.percentile(angles, 95))
    for name, start, end in (
        ("pose_score", 1, 2),
        ("score_nav", 2, 3),
        ("nav_cmd", 3, 4),
        ("rgb_cmd", 0, 4),
    ):
        durations[name] = [(row[end] - row[start]) / 1e6 for row in matched]
    for name, samples in durations.items():
        if samples:
            metrics[f"{name}_median_ms"] = float(np.median(samples))
            metrics[f"{name}_p95_ms"] = float(np.percentile(samples, 95))
    return metrics
