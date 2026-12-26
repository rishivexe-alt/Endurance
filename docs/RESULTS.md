# Results

## Gazebo, 26 December 2026

Three drones, all in one process (`INSPECT_SINGLE=1`), on a laptop with 8 GB of memory.

| | Run 1 | Run 2 | Run 3: drone 1 fails |
|---|---|---|---|
| Segments | 13/13 | 13/13 | 13/13 |
| `S` to last segment, wall clock | 392 s | 494 s | 342 s |
| Closest between active drones | 2.89 m | 1.90 m | 3.05 m |
| Closest to the turbine | 1.04 m | 1.05 m | 1.03 m |

Distances are recorded continuously by the operator console from `S` until the last segment is done, between drones that are broadcasting. Wall-clock time depends on how fast Gazebo runs on the machine (around 44 % of real time when I read it near run 1), so the runs are not a race against each other.

### Who inspected what

| Drone | Run 1 | Run 2 | Run 3 |
|---|---|---|---|
| 0 | rings 1, 4, 7; blade 3 back | rings 1, 5, 7; blade 2 back | rings 1, 4, 6; blade 2 front, blade 3 front and back |
| 1 | rings 2, 6; blade 3 front, blade 1 front | rings 3, 4; blade 3 back, blade 1 front and back | ring 2, then silent |
| 2 | rings 3, 5; blade 2 front and back, blade 1 back | rings 2, 6; blade 3 front, blade 2 front | rings 3, 5, 7; blade 2 back, blade 1 front and back |

Nobody assigned any of this, and it came out differently every time.

### Run 3, second by second

![Timeline of run 3](media/failure_timeline.png)

| Time | Event |
|---|---|
| 0.0 s | all three drones claim ring 1 |
| 0.2 s | they have settled on rings 1, 2 and 3 |
| 122 s | drone 1 claims ring 6 |
| 137 s | `fail 1`: drone 1 goes silent and hovers |
| 183 s | drone 0 finishes ring 4 and claims the abandoned ring 6 |
| 250 s | ring 6 done |
| 342 s | 13/13 |
| 382 s | `recover 1`: drone 1 rejoins, hears that everything is done, and heads home |

The logs are in [`results/`](../results). For runs 2 and 3 they hold the claims, releases and completions; for run 1, the completions.

![The turbine in Gazebo with the three drones at their start points](media/gazebo.png)

## Offline simulation

20 Hz control, 10 Hz broadcasts with 20 % packet loss, 5 cm position noise, and vehicles that follow their commands with a 0.4 s lag. A run fails if two drones come within 0.6 m of each other or a drone comes within 0.35 m of the turbine.

| Test | Result |
|---|---|
| All 156 routes between segments | at least 1.5 m from the turbine |
| 3, 4 and 5 drones, 100 missions each | all 13/13; closest pair 1.14 m, closest to the turbine 0.75 m |
| One drone alone | 13/13 in 420 s |
| 4 drones, 50 % packet loss | 13/13 |
| Each drone killed at 20, 60, 100 and 140 s, with 4 and 5 drones (36 missions) | 35 finish 13/13, 1 reports a segment blocked by the dead drone; closest to the turbine 0.89 m |
| Take-off, hold and land pressed in the middle of a mission | always safe, and the mission continues after a hold |

### Before and after optimising

Mean time until every drone is back home, 100 missions each, same flying speeds:

| Drones | First version | Now | |
|---|---|---|---|
| 3 | 257 s | 191 s | -26 % |
| 4 | 218 s | 159 s | -27 % |
| 5 | 163 s | 132 s | -19 % |

Most of it came from three changes: routes that cut corners and climb while turning (35 % shorter), segments that can be started from the nearest point, and no more slowing down at every waypoint.
