# Supplemental physical Spin trials

Keep these four pairs separate from the 23 [original pairs](trials.md).
Use one run per mode and row, seed 284, a fresh map every time, and
the same integrated revision for both modes. Keep every failure,
invalid trial and missing action. Run after the primary series.

## Why a separate fork

Offline replay of the initial Search records with the classifier from
`c62b3dd4725cd73f0cc8acf909e3b20b1dbe7d05` found no confirmed fork
between first loss and reacquisition. At each recorded pose after the
500 ms freshness window, use the map available by its timestamp and
apply its map-from-odometry correction to the 1.5 s observation history.
Discard poses whose truth differs by over 150 ms.

| Original case | First last-seen and fresh times (s) | Observation | Frontier | Ambiguous |
| --- | --- | ---: | ---: | ---: |
| scan_absent | 2.284 to 6.092 | 159 | 0 | 0 |
| scan_return | 2.304 to 6.044 | 83 | 79 | 0 |
| scan_late | 2.304 to 6.112 | 165 | 0 | 0 |

Later gaps lacked a reliable motion estimate. Search runs do not
establish what a predictive controller would see from its own path.
They also lack the local costmap needed to verify Spin clearance.

The separate `forked.xml` puts both arms ahead of the robot. The
centre divider spans x = -0.30 to 0.85 m and y = -2.56 to -2.44 m.
Each arm is 0.99 m wide and 1.15 m long. The camera, screen, initial
robot pose (-2.1, -2.5, 0), cube pose (-1.1, -2.2, 0) and target
commands are unchanged. The native 14.7 Hz RGB-D profile uses a 3 m
map range. Only the cube receives scripted motion.

## Predeclared cases

| Case | Simulation seconds | Target script | Required evidence |
| --- | ---: | --- | --- |
| spin_absent | 29 | scan_absent | One full turn, passive stop and no fresh marker. |
| spin_return | 29 | scan_return | Reverse at 7 to 10 s. A fresh ID during rotation cancels Spin. Follow resumes after release. |
| spin_late | 34 | scan_late | Reverse at 23 to 26 s. Require one full turn and a fresh sighting after passive entry without restart. |
| spin_cancel | 29 | scan_absent | Stop the active request once filtered odometry confirms positive rotation beyond 0.04 rad. Require cancellation and sustained rest. |

Use the [original physical loss and contact checks](trials.md). Each
launch and wall-clock limit is the scenario duration plus 60 s. Allow
20 s for shutdown and 5 s after a forced stop. At 1 rad/s and 1 rad/s²
a full turn needs at least 2π + 1 s. The last permissible dispatch is
about 8.717 s after the original capture. The 16 s deadline never moves.

Require a matching ambiguous decision, a single Spin UUID, action
acceptance, execution and a terminal status. Travel must be released
before dispatch and stay released during the turn. Match reports by
request, capture and deadline. Record time in simulation seconds and
raw timestamps in nanoseconds. Inconsistent delivery leaves the
result unconfirmed. Crossing into either arm during the first loss
without an observation fails. Check physical displacement and signed
yaw from MuJoCo robot poses between dispatch and the terminal report.
Wrap each angular difference onto the shortest arc and sum it.
Reject gaps over 150 ms, displacement over 0.02 m, or measured speed
or linear command over 0.02 m/s. A full turn must reach 2π and remain
below 2π + 0.12 rad, matching the Spin integration test. A canceled
partial turn must exceed 0.04 rad and stay below 2π.

The operator trigger uses EXECUTING and filtered odometry. It never uses
truth or a timer. Require a canceled status and rest from one second
after the request through the end. In Search, if Spin never starts,
leave the request untouched and mark the cancellation check inapplicable
(`applicable=0`, `rotation=0`). Keep any contacts and other failures.
A missing Spin in predictive mode fails this check.

## Reproduction

Use the integrated comparison CLI with `--predictive` from #285.
From its clean worktree run the following command once. The validator
records the revision, scenario, settings and launch command with each
trace. Inspect `outcome.json` for `angle_rad`, `displacement_m`,
`in_place`, `full_turn`, `applicable`, `branch_entry`, `rotation`,
`scan_s` and `terminal_s`. Missing measurements are unconfirmed.
Keep the separate directory for the supplemental comparison.

```bash
docker compose -p rc285 run --rm -T -e ROS_DOMAIN_ID=85 \
  -v "$(git rev-parse --path-format=absolute --git-common-dir):$(git rev-parse --path-format=absolute --git-common-dir):ro" \
  dev bash -ec '
    python -m colcon build --packages-up-to robocell_sim
    source install/setup.bash
    export PYTHONPATH="/ws:/ws/src/robocell_sim:$PYTHONPATH"
    git diff --exit-code HEAD
    root=log/rotations-285
    mkdir "$root"
    git rev-parse HEAD | tee "$root/revision"
    for name in spin_absent spin_return spin_late spin_cancel
    do
        for mode in search predictive
        do
            options=()
            if [[ $mode == predictive ]]; then options+=(--predictive); fi
            status=0
            python -m docs.following.validate --domain "$ROS_DOMAIN_ID" \
                --scenario "$name" --seed 284 --output "$root/$name/$mode" \
                "${options[@]}" || status=$?
            printf "%s,%s,%d\n" "$name" "$mode" "$status" >> "$root/status.csv"
        done
    done
  '
```
