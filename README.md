<h1 align="center">Endurance</h1>

<p align="center"><b>A leaderless drone swarm that inspects a wind turbine, and finishes the job even when it loses a drone.</b></p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Gazebo-simulation-F58113" alt="Gazebo">
  <img src="https://img.shields.io/badge/Python-3.10%2B-3776AB?logo=python&logoColor=white" alt="Python 3.10+">
  <img src="https://img.shields.io/badge/core-zero%20dependencies-2ea44f" alt="No dependencies in the core">
  <img src="https://img.shields.io/badge/license-MIT-blue" alt="MIT license">
</p>

<p align="center"><img src="docs/media/mission.gif" width="720" alt="Five simulated drones scan a wind turbine; one goes silent and the others finish its work"></p>

<p align="center"><i>Five drones in the offline simulation. Drone 2 dies at 42 s. Watch the orange ring bend around it.</i></p>

---

I named this after the ship in *Interstellar*: a ring, turning slowly around its axis, that keeps going after it gets damaged. That is close to what these drones do. They fly rings around the tower, and when one of them drops out, the mission carries on.

There is no leader. No drone hands out work, and neither does the operator. Every drone runs the same program, listens to the others, and decides for itself what to do next.

## What it does

- **Splits the turbine into 13 segments**: 7 rings around the tower and 6 passes along the blades, front and back.
- **Lets the drones divide the work themselves.** Each one claims the segment it can reach soonest, and conflicts are settled by a rule every drone applies in the same way.
- **Survives failures.** If a drone goes silent, its claim expires after one second. Another drone takes the segment, and everyone routes around the one hovering dead in the air.
- **Keeps its distance.** Safe routes, separation between drones and a last-moment guard against the turbine surface, active in every flight mode.
- **Runs without a simulator too.** The core is pure Python, so a whole mission can be tested in under a second.

## Results in Gazebo

Three missions with three drones. In the third one I killed a drone on purpose.

| | Run 1 | Run 2 | Run 3 (drone 1 fails) |
|---|:---:|:---:|:---:|
| Segments inspected | **13/13** | **13/13** | **13/13** |
| Closest to the turbine | 1.04 m | 1.05 m | 1.03 m |
| Closest between active drones | 2.89 m | 1.90 m | 3.05 m |
| Time on the wall clock | 392 s | 494 s | 342 s |

This is run 3, drawn from the drones' own logs:

<p align="center"><img src="docs/media/failure_timeline.png" width="860" alt="Timeline of run 3: drone 1 goes silent at 137 s, drone 0 takes over ring 6, and all 13 segments are done at 342 s"></p>

Offline I pushed it much harder, with 20 % packet loss, noisy positions and vehicles that lag their commands:

| Test | Outcome |
|---|---|
| 300 missions with 3, 4 and 5 drones | all 13/13, no collisions |
| Every drone killed at four different moments (36 missions) | 35 finish 13/13, 1 correctly reports a segment blocked by the dead drone |
| Half of all messages lost | 13/13 |
| One drone alone | 13/13 |

The full numbers are in [docs/RESULTS.md](docs/RESULTS.md), and the raw logs are in [`results/`](results).

## How it works

```mermaid
flowchart LR
    subgraph D["Every drone runs the same program"]
        direction TB
        H["Listen<br/>who claims what, what is done"] --> C["Claim<br/>the segment I reach soonest"]
        C --> R["Route<br/>safe path around the turbine"]
        R --> F["Fly and scan<br/>separation + clearance guard"]
        F --> H
    end
    D <-->|"/inspect/state, 10 Hz"| P["Other drones"]
    O["Operator console"] -->|"/inspect/cmd<br/>same command to all"| D
    D -->|"velocity"| G["Gazebo"]
    G -->|"pose"| D
```

When two drones want the same segment, both apply the same three checks in order: whoever is already scanning keeps it, then the one that gets there sooner, then the lower id. Nobody has to be asked. In run 3 all three drones claimed ring 1 at once, and about 0.2 s later they had settled on rings 1, 2 and 3.

The full reasoning is in [docs/DESIGN.md](docs/DESIGN.md).

## Try it

### Without ROS or Gazebo

You only need Python 3.10 or newer.

```bash
python3 tests/test_inspection.py          # planner, allocation, failures: about 5 s
python3 tests/test_inspection.py --full   # adds the failure matrix and 60 more missions
python3 tests/test_inspect_node.py 5      # the real ROS node code on a fake message bus
```

To make the animation above yourself: `pip install matplotlib pillow`, then `python3 tools/render_demo.py`.

### In Gazebo

You need ROS 2 Humble, Gazebo with `ros_gz`, and a running multi-drone simulation (I use [Aerostack2](https://github.com/aerostack2/aerostack2)) that provides, for each drone N:

- the pose on `/droneN/ground_truth/pose` and velocity control on `/gz/droneN/cmd_vel`
- the drone model at `/tmp/quadrotor_base_N.sdf`

The scripts look for the simulation workspace in `~/project_gazebo`. Set `SIM_WS` if yours is somewhere else.

```bash
./scripts/spawn_turbine.sh
./scripts/spawn_inspection_drones.sh 3
INSPECT_SINGLE=1 ./scripts/run_inspection.sh 3    # all drones in one process, light on memory
```

Then, in the console:

| Command | What happens |
|---|---|
| `T` | take off and hover at 3 m |
| `S` | start the inspection |
| `status` | where everyone is, what they claim, how close they came |
| `fail 1` / `recover 1` | silence a drone, bring it back |
| `H` | hold position (`S` continues) |
| `L`, then `q` | land, quit |

## What I learned building it

**Getting faster broke it.** I shortened the routes by a third, and some missions suddenly never finished. The top ring and two of the blade passes come within half a metre of each other. Two drones scanning them at the same moment pushed each other away forever, both perfectly polite. Segments that close now count as one claim, and a drone that makes no progress gives way.

**The dangerous bugs were in the boring commands.** The inspection itself was safe, but "take off" pressed in the middle of a mission sent drones home in a straight line, through the turbine. Now every movement goes through the same planner and the same safety layers.

**Measure before optimising.** The maths was never the bottleneck. The time went into detours and into slowing down at every waypoint. Fixing those cut missions by 19 to 27 % at the same flying speed.

## Project layout

```
src/        the swarm: geometry, decision logic, ROS 2 node, operator console
tests/      offline simulation and tests, no ROS needed
scripts/    spawn the turbine and the drones, start a mission
models/     the Gazebo turbine, generated from the same geometry the planner uses
tools/      make the animation and the timeline
results/    logs from the Gazebo runs
docs/       design and results
```

## About me

I'm Rishi, an Electronics and Communication Engineering student. I like getting to the *why* behind a system instead of memorising how it is used, and that has taken me from RTL design and digital systems to embedded platforms and real-time communication. This project sits where those meet: independent nodes, an unreliable channel, and a job that has to get done anyway.

If you have a question or an idea, open an issue. I'd like to hear it.

## License

[MIT](LICENSE)
