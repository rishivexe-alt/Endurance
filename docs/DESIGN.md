# Design

Why Endurance is built the way it is, from the geometry up.

## 1. The turbine

All lengths in metres. The tower stands at the origin and the rotor faces +x. The rotor is parked with one blade straight up, the way a turbine is stopped for inspection. The model is about 1:7 scale.

| Part | Geometry |
|---|---|
| Tower | cylinder, radius 0.6, height 11.7 |
| Nacelle | box, x -1.5 to 2.5, y -0.8 to 0.8, z 11.7 to 13.1 |
| Hub | sphere, radius 0.5, centre (3.0, 0, 12.4) |
| Blades | three, 6.0 long, in the plane x = 3.0, at 0, 120 and 240 degrees |

The planner and the Gazebo model share one source, [`src/turbine.py`](../src/turbine.py). `make_turbine_sdf.py` generates the SDF from it, so the two cannot disagree.

## 2. The inspection plan

| Segments | Path |
|---|---|
| 7 tower rings | full circles, 2 m from the surface, every 1.5 m from z = 1.5 to 10.5 |
| 6 blade passes | front and back of each blade, 2 m from the rotor plane |

A segment is done when one drone has flown every one of its waypoints at that distance. A half-finished scan does not count, so a segment taken over from a failed drone starts again from the beginning.

A ring can be entered at any of its 16 waypoints and a blade can be flown from either end. The drone picks whichever is nearer.

## 3. Sharing the work

### Why no leader?

A leader is the simplest way to divide work, and also the one drone the mission cannot lose. Without one, any drone can fail and nothing special has to happen.

### What each drone says

Ten times a second, on `/inspect/state`: position, velocity, the segment it claims, the cost of that claim, whether it is already scanning, and every segment it knows to be done.

### The rules

1. An idle drone claims the free segment it can reach soonest. The cost is the flying time of the actual safe route, not the straight-line distance.
2. If two drones hold the same claim, the one already scanning wins, then the lower cost, then the lower id. Both sides compute the same answer, so no negotiation is needed.
3. Two segments closer than 1.2 m to each other count as the same claim.
4. Finished segments are shared as a set that only ever grows. A lost message delays the news but cannot undo it, so every drone ends up with the same picture.
5. A drone that has been silent for 1 s loses its claim and becomes an obstacle.
6. A drone that makes no progress for 5 s next to another one gives way, the higher id first.

Costs are rounded *before* they are compared and sent. Without that, two drones could each believe they were cheaper by a tiny rounding difference, and neither would yield.

## 4. Getting around safely

If the straight line to the target is clear, the drone takes it. Otherwise it flies out to a circle of radius 8.5 m that clears every blade tip, goes around while climbing or descending, and comes back in. Then every corner that can safely be cut is removed.

To check a line, the code uses the fact that the distance to the turbine changes by at most one metre per metre flown. With 3 m to spare it can jump well ahead. That is faster than sampling at a fixed step, and it cannot skip over a thin blade.

There are four layers, and they work in every mode, including take-off, hold and landing:

| Layer | What it does |
|---|---|
| Planned route | keeps 1.5 m from the turbine, and never less than 1.0 m |
| Separation | pushes drones apart inside 2 m, much harder inside 1 m |
| Clearance guard | below 0.9 m from the turbine, removes any velocity towards it |
| Silent drones | routes and scan paths bend around them |

If a silent drone leaves no safe way to scan a segment, the segment is reported as blocked instead of being forced.

## 5. Software

```mermaid
flowchart TB
    T["turbine.py<br/>geometry, segments, routes"] --> I["inspection.py<br/>decisions, flight, safety"]
    I --> N["inspect_swarm.py<br/>ROS 2 node"]
    I --> S["tests/inspect_sim.py<br/>offline simulation"]
    T --> M["make_turbine_sdf.py<br/>Gazebo model"]
    T --> C["inspect_cli.py<br/>operator console"]
```

The decision code knows nothing about ROS. It takes a time, a position and messages, and returns a velocity. The same class therefore runs in Gazebo and in a test that flies a full mission in a fraction of a second.

| Topic | Type | Purpose |
|---|---|---|
| `/inspect/state` | `std_msgs/String` (JSON) | what every drone broadcasts, 10 Hz |
| `/inspect/cmd` | `std_msgs/String` | operator commands, the same for every drone |
| `/droneN/ground_truth/pose` | `geometry_msgs/PoseStamped` | own position from the simulator |
| `/gz/droneN/cmd_vel` | `geometry_msgs/Twist` | own velocity command, 20 Hz |

The pose subscription keeps only the newest message. For control, a queue of old positions is worse than none.
