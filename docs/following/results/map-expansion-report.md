# ArUco dynamic-following validation

Seed: 174

| Scenario | Contacts | Distance, m | Reaction, s | Stop, s | Recovery, s | Result |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| map_expansion | 0.000 | 1.164 | — | — | — | PASS |

Completed: 1/1 scenarios passed

Ground truth is used only for these metrics, never for robot control.

The D415 has a narrow field of view; obstacles outside it cannot affect navigation until observed. Occlusion can therefore hide both the target and a moving hazard.
