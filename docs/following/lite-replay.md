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

Use a built ROS 2 Jazzy workspace with the [workshop dependencies](../development.md).
Start in the clean Sim checkout. Export `LITE` as the clean Lite checkout
at the pinned revision for the YAML fixtures. The controller comes from
Algorithms. Sim supplies the ROS replay adapter.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python -m pip install --group workshop --group transfer --group benchmark
export ROS_DOMAIN_ID=32
export ROS_REV="$(git rev-parse HEAD)"
export LITE_REV="$(git -C "$LITE" rev-parse HEAD)"
export OUTPUT="$(mktemp -d)"
python -m pytest -q src/robocell_sim/test/test_lite_replay.py
python - <<'PY'
import json
import os
from importlib.metadata import distribution
from pathlib import Path

from robocell_bench.trial import Trial
from robocell_sim.lite import Lite
from robocell_lite import trace
from robocell_lite.scenario import load
from robocell_lite.trial import opened
from robocell_sim.lite_replay import Replay

output = Path(os.environ["OUTPUT"])


def revision(package):
    source = distribution("robocell-" + package).read_text("direct_url.json")
    return json.loads(source)["vcs_info"]["commit_id"]


assert revision("lite") == os.environ["LITE_REV"]
revisions = trace.Revisions(revision("lite"), revision("algorithms"))
checks = []
for case in ("corridor", "dropout"):
    scenario = load(Path(os.environ["LITE"]) / "scenarios" / f"{case}.yaml")
    for name, predictive in (("Search", False), ("Predictive", True)):
        settings = {
            "policy": name, "marker": "blue", "predictive": predictive,
            "core": revision("core"), "bench": revision("bench"),
        }
        replay = Replay(Lite("blue", predictive), os.environ["ROS_REV"])
        for seed in range(284, 289):
            simulation = opened(scenario)
            Trial(simulation, seed, 2000).run(Lite("blue", predictive))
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
