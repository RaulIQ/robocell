"""Write a compact visual and machine-readable following validation report."""

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import final

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from docs.following.metrics import Sample
from docs.following.scenarios import Scenario


@final
@dataclass(frozen=True)
class Record:
    """Keep all evidence and the outcome of one completed scenario."""

    scenario: Scenario
    samples: list[Sample]
    events: dict[str, list[float]]
    outcome: dict[str, object]


def write(
    output: Path, profile: dict[str, object], records: list[Record]
) -> None:
    """Save reproduction inputs, metrics, verdicts and trajectory figures."""
    output.mkdir(parents=True, exist_ok=True)
    scenarios = {
        record.scenario.name: {
            "passed": not record.outcome["failures"],
            "duration_s": record.samples[-1].moment if record.samples else 0.0,
            "metrics": {
                name: value if math.isfinite(value) else None
                for name, value in record.outcome.items()
                if name != "failures"
            },
            "failures": record.outcome["failures"],
        }
        for record in records
    }
    (output / "summary.json").write_text(
        json.dumps(
            {"profile": profile, "scenarios": scenarios},
            indent=2,
            allow_nan=False,
        )
        + "\n"
    )
    lines = [
        "# ArUco dynamic-following validation",
        "",
        f"Seed: {profile['seed']}",
        "",
        "| Scenario | Contacts | Distance, m | Reaction, s | Stop, s | Recovery, s | Result |",
        "| --- | ---: | ---: | ---: | ---: | ---: | --- |",
    ]
    for record in records:
        metrics = {
            name: value
            for name, value in record.outcome.items()
            if name != "failures"
        }
        values = [
            number(metrics.get(name))
            for name in (
                "contacts",
                "distance_m",
                "reaction_s",
                "stop_s",
                "recovery_s",
            )
        ]
        lines.append(
            f"| {record.scenario.name} | {values[0]} | {values[1]} | {values[2]} | {values[3]} | {values[4]} | {'PASS' if not record.outcome['failures'] else 'FAIL'} |"
        )
    passed = sum(not record.outcome["failures"] for record in records)
    lines.extend(
        [
            "",
            f"Completed: {passed}/{len(records)} scenarios passed",
            "",
            "Ground truth is used only for these metrics, never for robot control.",
            "",
            "The D415 has a narrow field of view; obstacles outside it cannot affect navigation until observed. Occlusion can therefore hide both the target and a moving hazard.",
            "",
        ]
    )
    (output / "report.md").write_text("\n".join(lines))
    trajectories(output, records)
    series(output, records)


def number(value: object) -> str:
    """Format an optional numeric metric for the summary table."""
    if value is None:
        return "—"
    return (
        f"{value:.3f}"
        if isinstance(value, float) and math.isfinite(value)
        else "—"
    )


def trajectories(output: Path, records: list[Record]) -> None:
    """Draw ground-truth paths for visual inspection of all scenarios."""
    figure, axes = plt.subplots(2, 2, figsize=(11, 9))
    for axis, record in zip(axes.flat, records, strict=False):
        for name, label in (
            ("robot", "Robot"),
            ("target", "Target"),
            ("obstacle", "Obstacle"),
        ):
            poses = [getattr(sample.state, name) for sample in record.samples]
            axis.plot(
                [pose.x for pose in poses],
                [pose.y for pose in poses],
                label=label,
            )
        axis.set_title(record.scenario.name)
        axis.set_xlabel("world x [m]")
        axis.set_ylabel("world y [m]")
        axis.axis("equal")
        axis.grid(alpha=0.3)
        axis.legend()
    figure.tight_layout()
    figure.savefig(output / "trajectories.png", dpi=160)
    plt.close(figure)


def series(output: Path, records: list[Record]) -> None:
    """Plot the steady distance and target-loss recovery evidence."""
    for name in ("moving_stop", "loss_recovery"):
        record = next(
            (item for item in records if item.scenario.name == name), None
        )
        if record is None:
            continue
        figure, axis = plt.subplots(figsize=(9, 4))
        moments = [sample.moment for sample in record.samples]
        if name == "moving_stop":
            axis.plot(
                moments,
                [
                    math.hypot(
                        sample.state.target.x - sample.state.robot.x,
                        sample.state.target.y - sample.state.robot.y,
                    )
                    for sample in record.samples
                ],
            )
            axis.set_ylabel("Target distance [m]")
        else:
            axis.plot(moments, [sample.speed for sample in record.samples])
            axis.set_ylabel("Robot speed [m/s]")
            for moment in record.events.get("loss", []):
                axis.axvline(
                    moment, color="red", linestyle="--", label="Target lost"
                )
            axis.legend()
        axis.set_xlabel("Simulation time [s]")
        axis.grid(alpha=0.3)
        figure.tight_layout()
        figure.savefig(output / f"{name}.png", dpi=160)
        plt.close(figure)
