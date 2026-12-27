# Search and Predictive in RoboCell Lite

Use Python 3.12 or later and clean checkouts of RoboCell and
[RoboCell Lite](https://github.com/RaulIQ/robocell-lite) 0.2. Run from the
RoboCell root. Set `LITE` to the Lite checkout. The adapter needs no ROS
installation. Other RoboCell entry points work without Lite.

```sh
export LITE="$(cd ../robocell-lite && pwd)"
python3 -m venv "$LITE/.venv"
. "$LITE/.venv/bin/activate"
python -m pip install -e "$LITE" pytest PyHamcrest
export PYTHONPATH="$PWD/src/robocell_sim:$LITE/src"
export MYPYPATH="$LITE/src"
python -m pytest -q src/robocell_sim/test/test_lite.py
```

Keep Lite's `src` on both paths for the optional EO type checks. When
running EO in a container, mount the checkout there and use its in-container
path. Without Lite, pytest collects the full suite and marks only the
adapter tests as skipped.

## Repeat the seven benchmarks

Each run writes a fresh temporary directory. The JSON traces contain the
resolved scenario, configuration, seed, revisions and ordered events.
The CSV files record losses. Save the printed verdicts alongside them.
The second trial checks repeatability. The replay check feeds only recorded
public observations to a reset controller and compares each complete action.

```sh
export SIMULATOR="$(git -C "$LITE" rev-parse HEAD)"
export CONTROLLER="$(git rev-parse HEAD)"
python - <<'PY'
import os
from pathlib import Path
from tempfile import mkdtemp

from robocell_lite import contracts as c, metrics, trace
from robocell_lite.scenario import load
from robocell_lite.simulation import Simulation, run_trial
from robocell_sim.lite import Lite

output = Path(mkdtemp(prefix="following-"))
print(output)
revisions = trace.Revisions(os.environ["SIMULATOR"], os.environ["CONTROLLER"])
for path in sorted((Path(os.environ["LITE"]) / "scenarios").glob("*.yaml")):
    for name, predictive in (("Search", False), ("Predictive", True)):
        prefix = output / f"{path.stem}-{name}"
        settings = {"policy": name, "marker": "blue", "predictive": predictive}
        policy = Lite("blue", predictive)
        simulation = Simulation(load(path))
        report = run_trial(simulation, policy, seed=284)
        trace.write(prefix.with_suffix(".json"), simulation.trace(settings, revisions))
        saved = trace.read(prefix.with_suffix(".json"))
        metrics.write(prefix.with_suffix(".csv"), report)
        _, contacts, verdict = report
        print(prefix.name, verdict, contacts)
        assert run_trial(simulation, policy, seed=284) == report == metrics.score(saved)
        assert simulation.trace(settings, revisions) == saved
        policy.reset()
        duration = saved()["scenario"]()["run"]()["duration"]
        actions = [
            policy.step(obs)()
            for obs in trace.observations(saved, duration)[:-1]
        ]
        assert [x for a in actions for x in (a["command"], a["diagnostics"])] == [
            data
            for event in saved()["events"]
            if c.command(data := event()["data"]) or c.diagnostics(data)
        ]
PY
```

### Observed outcomes

At [Lite 0e2d82c](https://github.com/RaulIQ/robocell-lite/tree/0e2d82c63af19b913982c826c13d12016573e4dd)
and the adapter in [#299](https://github.com/RaulIQ/robocell/issues/299),
all 14 trials with seed 284 repeated exactly and replayed the same actions.
Both policies recorded zero contacts. Both failed `bend` and `double-bend`
without reacquiring the marker. The other ten trials were `unscored`.
During `dropout`, both policies resumed following at 2.0 s. No benchmark
path supported a forecast through the next tick. The adapter tests include
a synthetic corridor with enough observed space to exercise that case.

## What the experiment measures

`Lite("blue", False)` runs Search. Pass `True` for Predictive. Both use
`Session(Search(...))` with a 1 m stand-off and a 16 s request timeout
from the last accepted capture. Reset starts a new request. Only newly
delivered, strictly newer matching detections up to 0.5 s old refresh the
track. A sampled miss and an unsampled tick both leave its age unchanged
at the same clock time. Lite already supplies world coordinates, so the
map and odometry frames coincide. The adapter uses the estimated robot pose
to express positions in the base frame and rounds times to nanoseconds.

For exact forecast scoring, use a fixed step of whole nanoseconds, such
as 0.04 s or the benchmarks' 0.1 s. Lite matches forecasts to exact tick
times. With a step such as 0.0166666667 s, rounding the observation times
to RoboCell's integer nanoseconds can shift the next forecast off the
tick and reduce measured coverage.

Search uses `Sightline` and `Vantage` for the lost marker. Predictive passes
the observed cells and recent track through `Junction`, `Lookout` and
`Recovery`. An ambiguous turn can trigger one `Revolution` at 1 rad/s.
The synchronous planner tries a straight segment and two axis-aligned
elbows for the **target**. `Clearance` must verify the path within the
selected passage. Only travel with a validated, non-exhausted forecast
uses `Predict`. Forecasts extend one observed tick interval when the path
supports it. A scan, observation goal or exhausted endpoint earns no
predictive travel credit.

The **robot** steers directly to each selected waypoint, requesting at
most 0.22 m/s and 0.8 rad/s. It translates only within 0.25 rad of the
bearing and aligns to the final heading within 0.12 m. Lite applies its
own dynamics and collision checks. There is no NavFn, MPPI, ROS action
latency, goal rejection feedback or guaranteed obstacle avoidance. A
failed bend or missing forecast is an experimental result.

These trials exercise decisions in Lite. Full-system transfer still needs
[paired validation](https://github.com/RaulIQ/robocell-lite/blob/main/docs/validation.md)
with RoboCell recordings, matched observation and command replay, measured
sensor and motion calibration, and independent held-out closed loops.
