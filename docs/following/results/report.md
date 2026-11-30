# ArUco dynamic-following validation

Seed: 174

| Scenario | Contacts | Distance, m | Reaction, s | Stop, s | Recovery, s | Result |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| moving_stop | 0.000 | 1.161 | — | — | — | PASS |
| crossing_obstacle | 0.000 | — | 0.000 | — | — | PASS |
| loss_recovery | 0.000 | — | — | 0.098 | 0.450 | PASS |
| unreachable | 0.000 | — | — | — | — | PASS |

Completed: 4/4 scenarios passed

Ground truth is used only for these metrics, never for robot control.

The D415 has a narrow field of view; obstacles outside it cannot affect navigation until observed. Occlusion can therefore hide both the target and a moving hazard.
