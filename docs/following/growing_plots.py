"""Draw registered map snapshots and timelines from archived ROS runs."""

import base64
import csv
import json
import math
import sys
import zlib
from itertools import pairwise
from pathlib import Path

import numpy as np
from matplotlib import pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.transforms import Affine2D

from docs.following.comparison import aligned, register
from docs.following.growing import measured, supported
from docs.following.map_comparison import background

BLUE = "#155aa2"
RED = "#bf431f"
GREEN = "#007d58"
PURPLE = "#7040a0"
GOLD = "#b56a00"
STATES = {
    "Observe": GREEN,
    "Predict": PURPLE,
    "At limit": GOLD,
    "Hold": "#64778a",
    "Scan": "#217bad",
}


def phase(report: dict) -> str:
    """Classify the commanded action independently of retained path data."""
    if report["action"] != "travel":
        return "Scan" if report["action"] == "scan" else "Hold"
    if report["reason"] in ("shared", "observation", "survey"):
        return "Observe"
    return "Predict" if supported(report) else "At limit"


def recording(row: dict) -> tuple:
    """Register every estimate at decision time with evaluation truth."""
    root = Path(row["trial"])
    folder = root / root.name
    trace = [json.loads(s) for s in (folder / "navigation.jsonl").read_text().splitlines()]
    samples = measured(folder)
    start = next(p["time"] for p in trace if p["event"] == "start")
    last = float(row["last"])
    stop = min(
        last + 16, float(row["fresh"]) if row["fresh"] != "-" else math.inf, samples[-1].moment
    )
    truth = {
        p["data"]["stamp_ns"] / 1e9: p["data"]["world"] for p in trace if p["event"] == "truth"
    }
    frames = [
        (round(d["stamp_ns"] / 1e9 - start, 9), d, tf)
        for d, tf, _ in aligned(trace, samples, start, truth)
        if d["capture_ns"] == round((start + last) * 1e9)
        and d["stamp_ns"] < round((start + stop) * 1e9)
    ]
    return samples, trace, frames, last, stop


def snapshot(ax, run: tuple, time: float, title: str) -> None:
    """Draw only the current path, including any withdrawal at this tick."""
    samples, trace, frames, _, stop = run
    shown = [f for f in frames if f[0] <= time]
    entry = next(p for p in reversed(trace) if p["event"] == "map" and p["time"] <= time + 1e-8)
    if shown:
        entry = next(
            (
                p
                for p in reversed(trace)
                if p["event"] == "map" and p["data"]["stamp_ns"] == shown[-1][1]["map_ns"]
            ),
            entry,
        )
    grid = entry["data"]
    frame = next(
        p
        for p in reversed(trace)
        if p["event"] == "pose"
        and 0 <= entry["receipt_ns"] / 1e9 - p["time"] <= 0.15
        and abs(p["time"] - p["truth_time"]) <= 0.15
    )
    shift = register((0, 0), frame["map_to_odom"], frame["odom_from_base"], frame["truth"])
    transform = Affine2D().rotate(frame["truth"][2] - frame["map"][2]).translate(*shift)
    cells = np.frombuffer(zlib.decompress(base64.b64decode(grid["cells"])), np.int8)
    background(ax, cells.reshape(-1, grid["width"]), grid["origin"], grid["resolution"], transform)
    for name, color in (("robot", BLUE), ("target", RED)):
        route = [getattr(s.state, name) for s in samples if s.moment <= min(time, stop)]
        ax.plot(
            [p.x for p in route],
            [p.y for p in route],
            color=color,
            lw=2.4,
            marker="o",
            ms=5,
            markevery=[-1],
        )
    views = {}
    for _, d, tf in shown:
        if phase(d) == "Observe" and d.get("goal"):
            x, y, yaw = d["goal"]
            views[(x, y, yaw)] = tf
    for (x, y, yaw), tf in views.items():
        a, b = register((x, y), *tf)
        u, v = register((x + 0.35 * math.cos(yaw), y + 0.35 * math.sin(yaw)), *tf)
        ax.annotate("", (u, v), (a, b), arrowprops=dict(color=GREEN, arrowstyle="-|>", lw=1.6))
        ax.scatter(a, b, color=GREEN, s=12, zorder=5)
    if shown:
        _, d, tf = shown[-1]
        if d["path"]:
            ax.plot(*zip(*(register(p, *tf) for p in d["path"])), color=PURPLE, lw=2, ls="--")
        if "target" in d:
            ax.scatter(
                *register(d["target"], *tf),
                marker="D",
                s=38,
                edgecolor="white",
                linewidth=0.6,
                color=PURPLE if supported(d) else GOLD,
                zorder=6,
            )
    ax.set_title(f"{time:.2f} s   {title}", loc="left", fontsize=10, weight="bold")
    for spine in ax.spines.values():
        spine.set_visible(False)


def sequence(before: tuple, after: tuple, output: Path) -> None:
    """Compare successive grid revisions in the two single-bend runs."""
    fig, axes = plt.subplots(4, 3, figsize=(13, 10.7))
    moments = (4.46, 6.11, 7.18, 8.57, 9.38, 12.92)
    for i, run in enumerate((before, after)):
        for ax, time in zip(axes[i * 2 : i * 2 + 2].flat, moments):
            states = [phase(d) for t, d, _ in run[2] if t <= time]
            snapshot(ax, run, time, states[-1] if states else "No decision")
    fig.text(0.02, 0.967, "Reference  /  live SLAM, single bend", size=14, weight="bold")
    fig.text(0.02, 0.5, "Integrated  /  same scenario seconds", size=14, weight="bold")
    axes[0, 0].get_gridspec().update(
        left=0.02, right=0.98, bottom=0.065, top=0.93, hspace=0.38, wspace=0.08
    )
    for ax in axes[2:].flat:
        box = ax.get_position()
        ax.set_position([box.x0, box.y0 - 0.02, box.width, box.height])
    save(fig, output)


def views(run: tuple, output: Path) -> None:
    """Show the recorded double-bend decisions on both sides of exhaustion."""
    fig, axes = plt.subplots(1, 3, figsize=(13, 3.4))
    for ax, time in zip(axes, (3.90, 7.40, 12.35)):
        d = next(d for t, d, _ in reversed(run[2]) if t <= time)
        snapshot(ax, run, time, d["reason"].capitalize())
    fig.tight_layout(rect=(0, 0.13, 1, 1))
    save(fig, output)


def save(fig, output: Path) -> None:
    """Keep the map legend identical across experiments."""
    handles = [
        Patch(color=c, label=l) for c, l in (("#c4ced7", "Unknown"), ("#28394b", "Occupied"))
    ]
    for color, name, marker, style in (
        (BLUE, "Robot", "o", "-"),
        (RED, "Target", "o", "-"),
        (PURPLE, "Path", "", "--"),
        (PURPLE, "Estimate", "D", ""),
        (GOLD, "Endpoint", "D", ""),
        (GREEN, "View", ">", "-"),
    ):
        handles.append(Line2D([], [], color=color, label=name, marker=marker, ls=style))
    fig.legend(handles=handles, loc="lower center", ncol=8, frameon=False, fontsize=9)
    fig.savefig(output, dpi=145, bbox_inches="tight")
    plt.close(fig)


def timeline(runs: list, output: Path) -> None:
    """Plot workshop coordinates and commanded states on the same clock."""
    fig, axes = plt.subplots(
        3,
        2,
        figsize=(12, 6),
        sharex=True,
        sharey="row",
        gridspec_kw={"height_ratios": [3, 3, 0.62]},
    )
    for col, (title, run) in enumerate(runs):
        samples, _, frames, last, stop = run
        axes[0, col].set_title(title, loc="left", weight="bold")
        shown = [s for s in samples if last <= s.moment < stop]
        for i, name in enumerate(("x", "y")):
            ax = axes[i, col]
            for label, color in (("target", RED), ("robot", BLUE)):
                ax.plot(
                    [s.moment for s in shown],
                    [getattr(getattr(s.state, label), name) for s in shown],
                    color=color,
                    lw=2,
                    label=label.title(),
                )
            for moving, color in ((True, PURPLE), (False, GOLD)):
                marks = [
                    (t, register(d["target"], *tf)[i])
                    for t, d, tf in frames
                    if "target" in d and supported(d) == moving
                ]
                if marks:
                    ax.scatter(*zip(*marks), color=color, s=9, zorder=4)
            ax.grid(color="#e1e5eb", lw=0.6)
            if not col:
                ax.set_ylabel(f"World {name} (m)")
        ax = axes[2, col]
        stamps = [t for t, _, _ in frames] + [stop]
        for (_, d, _), (a, b) in zip(frames, pairwise(stamps)):
            ax.axvspan(a, min(a + 0.25, b), color=STATES[phase(d)], lw=0)
        ax.set(yticks=[], xlabel="Scenario time (s)")
        if not col:
            ax.set_ylabel("Action")
        for ax in axes[:, col]:
            ax.set_xlim(last, last + 16)
            for spine in ax.spines.values():
                spine.set_visible(False)
    handles = [
        Line2D([], [], color=RED, label="Target"),
        Line2D([], [], color=BLUE, label="Robot"),
        Line2D([], [], color=PURPLE, label="Estimate", marker=".", ls=""),
        Line2D([], [], color=GOLD, label="Endpoint", marker=".", ls=""),
    ]
    handles.extend(Patch(color=c, label=name) for name, c in STATES.items() if name != "Scan")
    fig.legend(handles=handles, loc="lower center", ncol=8, frameon=False, fontsize=9)
    fig.tight_layout(rect=(0, 0.07, 1, 1))
    fig.savefig(output, dpi=145, bbox_inches="tight")
    plt.close(fig)


def paired(old: list, new: list, output: Path) -> None:
    """Compare supported travel with travel after reaching the path limit."""
    fig, axes = plt.subplots(1, 2, figsize=(11, 5), sharey=True)
    names = [
        f"{Path(r['trial']).parent.name.capitalize()} · {Path(r['trial']).name.split('_')[0]}"
        for r in old
    ]
    for axis, title, rows in zip(axes, ("Reference", "Integrated"), (old, new)):
        for y, row in enumerate(rows):
            offset = 0.0
            active = float(row["moving"])
            for width, color in (
                (active, PURPLE),
                (float(row["predicted"]) - active, GOLD),
                (float(row["observation"]), GREEN),
            ):
                axis.barh(y, width, left=offset, color=color, height=0.54)
                offset += width
            axis.text(offset + 0.035, y, row["kind"], va="center", fontsize=9)
        axis.set(xlim=(0, 2.45), xlabel="Attributed robot travel (m)")
        axis.set_title(title, loc="left", weight="bold")
        axis.set_yticks(range(len(names)), labels=names)
        axis.grid(axis="x", color="#e1e5eb")
        axis.set_axisbelow(True)
        axis.tick_params(length=0)
        for spine in axis.spines.values():
            spine.set_visible(False)
    axes[0].invert_yaxis()
    fig.legend(
        handles=[
            Patch(color=c, label=l)
            for c, l in (
                (PURPLE, "Supported prediction"),
                (GOLD, "Exhausted path"),
                (GREEN, "Observation"),
            )
        ],
        loc="lower center",
        ncol=3,
        frameon=False,
    )
    fig.tight_layout(rect=(0, 0.08, 1, 1))
    fig.savefig(output, dpi=145, bbox_inches="tight")
    plt.close(fig)


def main(root: Path) -> None:
    """Resolve the same first trial per mode in both series."""

    def rows(name: str) -> list:
        with (root / name).open() as stream:
            data = {
                tuple(Path(row["trial"]).parts[-2:]): row
                for row in csv.DictReader(stream)
                if ("/final/" in row["trial"] or "/confirmation/" in row["trial"])
                and row["episode"] == "1"
            }
        return [
            data[mode, f"{bend}_bend_outage"]
            for mode in ("full", "partial", "connected", "live")
            for bend in ("single", "double")
        ]

    old, new = rows("growing-baseline.csv"), rows("growing-integrated.csv")
    paired(old, new, root / "growing-travel.png")
    before, after = recording(old[-2]), recording(new[-2])
    sequence(before, after, root / "growing-sequence.png")
    views(recording(new[-1]), root / "growing-views.png")
    timeline(
        [("Reference  /  live single", before), ("Integrated  /  live single", after)],
        root / "growing-timeline.png",
    )


if __name__ == "__main__":
    main(Path(sys.argv[1]))
