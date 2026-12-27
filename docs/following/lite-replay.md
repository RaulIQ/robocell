# Check Lite commands over ROS 2

`Replay(policy, ros_revision)(reference)` runs a controller on the public
observations of a version 1 Lite trace. It returns a separate command
recording. Supply the same controller implementation, marker, settings
and revision as the direct run. Replay preserves that metadata and cannot
verify the identity of the Python object you pass in.

Each call resets the controller and creates a fresh Jazzy context and
a node under a random `/lite_…` namespace. The node ignores global remaps.
One reliable ROS topic carries complete JSON observations as
`std_msgs/String`. The controller receives the decoded snapshot, including
the estimated pose, grid, frames and scans. A delivered frame with no
detections remains distinct from an absent delivery. The second topic
carries the requested forward speed and yaw rate in `geometry_msgs/TwistStamped`
before limiting. No deployment topic is used.

Allow five seconds for each discovery and response. Use steps of whole
nanoseconds. Each returned event uses the simulation tick time. The
terminal observation has no command. A missing tick, changed message or
unexpected stamp aborts the exchange. Only the evaluator retains the
scenario and seed. Neither topic carries world events, reference commands
or diagnostics.

## Run the calibration replay

Use ROS 2 Jazzy with the RoboCell Python dependencies. Start in this
checkout with clean sources. Set `LITE` to a
[Lite checkout with standalone preflight](https://github.com/RaulIQ/robocell-lite/issues/37)
and `POLICY` to the [Search and Predictive checkout](https://github.com/RaulIQ/robocell/pull/300).
The last Python path entry exposes its `lite.py` independently while these
changes are in separate branches. Use the same base following code in
both RoboCell checkouts. Once combined, `POLICY` can point at this checkout.

```bash
source /opt/ros/jazzy/setup.bash
export LITE="$(cd ../robocell-lite && pwd)"
export POLICY="$(cd ../robocell-299 && pwd)"
export PYTHONPATH="$PWD/src/robocell_sim:$LITE/src:$PYTHONPATH:$POLICY/src/robocell_sim/robocell_sim"
export ROS_DOMAIN_ID=32
export ROS_REV="$(git rev-parse HEAD)"
export LITE_REV="$(git -C "$LITE" rev-parse HEAD)"
export POLICY_REV="$(git -C "$POLICY" rev-parse HEAD)"
export OUTPUT="$(mktemp -d)"
python -m pytest -q src/robocell_sim/test/test_lite_replay.py
python - <<'PY'
import json
import os
from pathlib import Path

from lite import Lite
from robocell_lite import trace
from robocell_lite.scenario import load
from robocell_lite.simulation import Simulation, run_trial
from robocell_sim.lite_replay import Replay

output = Path(os.environ["OUTPUT"])
revisions = trace.Revisions(os.environ["LITE_REV"], os.environ["POLICY_REV"])
checks = []
for case in ("corridor", "dropout"):
    scenario = load(Path(os.environ["LITE"]) / "scenarios" / f"{case}.yaml")
    for name, predictive in (("Search", False), ("Predictive", True)):
        settings = {"policy": name, "marker": "blue", "predictive": predictive}
        replay = Replay(Lite("blue", predictive), os.environ["ROS_REV"])
        for seed in range(284, 289):
            simulation = Simulation(scenario)
            run_trial(simulation, Lite("blue", predictive), seed)
            source = simulation.trace(settings, revisions)
            stem = f"{case}-{name}-{seed}"
            pair = {"lite": f"{stem}.json", "robocell": f"{stem}-ros.json"}
            trace.write(output / pair["lite"], source)
            trace.write(output / pair["robocell"], replay(source))
            checks.append(pair)
manifest = {"synthetic": False, "checks": checks}
(output / "checks.json").write_text(json.dumps(manifest, indent=2))
PY
python -m robocell_lite.compare --preflight "$OUTPUT/checks.json" > "$OUTPUT/report.json"
echo "$OUTPUT"
```

Keep all 20 pairs, the manifest and the report. Require identical public
inputs and at most 10⁻⁹ absolute error per command component. This checks
transport of matched observations and commands through ROS. Native Nav2
control, motion calibration, resource cost and closed-loop transfer to
MuJoCo still require independent measurements.
