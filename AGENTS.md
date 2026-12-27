# Working on RoboCell

Use [Recovery-v0](docs/recovery.md) for Python experiments. Preserve the
ordinary ROS 2 workshop, its command arbitration, STOP and contact protection.
Use private ROS endpoints for experiments. Only sensor estimates may reach
the policy. Never publish physical truth as localization.

Only `src/robocell_sim/robocell_sim/environment.py` may import Gymnasium in
the package. Limit it to registration, spaces, standard API signatures and
delegation. Keep validation, physics, measurement processing, reward and
termination in audited modules. No other EO exclusions are permitted.
Run the [development checks](docs/development.md), the full EO audit and
the common Gymnasium tests. Test the original installation without Gymnasium.
Never run two heavy simulation suites at once.
