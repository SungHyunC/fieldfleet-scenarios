# FieldFleet Scenarios

FieldFleet runs a civilian land survey on a synthetic grid. Three simulated drones take off, follow A* waypoints around a forbidden rectangle, survey nine cells, and land at their assigned pads. In the seed-42 crash run, drone 1 stopped at **10.0 s** while the fleet had finished **3 of 9 tasks**. Drone 0 took over its three assignments, and the two survivors landed with **9 of 9 complete** at **33.0 s**.

This replay follows the integrated seed-42 crash run from launch through task reassignment and both surviving landings.

![Animated 3D replay of the seed-42 FieldFleet survey: drone 1 fails at 10 seconds, drone 0 takes over three tasks, and both survivors land at 33 seconds with nine of nine cells surveyed.](https://raw.githubusercontent.com/SungHyunC/fieldfleet-scenarios/a0c29b0e31e735e0719d9279e11bb2d7b78dfc53/docs/media/fieldfleet-seed42-replay.webp)

**[Watch the full 1080p replay (MP4)](https://raw.githubusercontent.com/SungHyunC/fieldfleet-scenarios/a0c29b0e31e735e0719d9279e11bb2d7b78dfc53/docs/media/fieldfleet-seed42-replay.mp4)**

The airframes, scale, attitude, and visual cues are illustrative. [Recording provenance and render steps](docs/replay/README.md)

![Plan-view trajectories from the seed-42 crash bag. All tracks use the corridor south of the forbidden rectangle. A cross marks the crash, and the run summary shows nine tasks complete and three reassignments.](docs/crash-seed42.png)

## Quick start

Use Ubuntu 24.04 with ROS 2 Jazzy installed, or use the official `ros:jazzy-ros-base-noble` container. From a clean checkout, the scripts install the extra packages, build the demo, run the launch tests, and analyze the resulting bags. [Jazzy installation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)

```bash
git clone https://github.com/SungHyunC/fieldfleet-scenarios.git
cd fieldfleet-scenarios
bash scripts/install_jazzy_deps.sh
bash scripts/reproduce.sh 42 results/seed-42
```

The test runner expects each scenario to complete all nine surveys. Each scenario directory under `results/seed-42/analysis/` gets `trajectories.png`, `summary.csv`, `events.csv`, and `report.md`. The matching ROS 2 bags are under `results/seed-42/bags/`. Choose a fresh output directory when repeating the command.

With Docker, run the same workflow from the cloned checkout. The container installs dependencies in its own filesystem and writes the results into the mounted checkout.

```bash
docker run --rm -v "$PWD:/work" -w /work ros:jazzy-ros-base-noble \
  bash -lc 'bash scripts/install_jazzy_deps.sh && bash scripts/reproduce.sh 42 results/seed-42'
```

To run one scenario after the build and analyze its bag, use the installed launch entry point.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch fieldfleet_scenarios survey.launch.py scenario:=crash seed:=42 bag_dir:=survey-bag
.venv/bin/python -m fieldfleet_analysis survey-bag --output results/one-crash
```

`scenario` accepts `baseline`, `crash`, `blocked`, or `proximity`. Set `scenario_file` to run a custom YAML. Pass a new directory for `bag_dir`. The simulation samples every 0.5 simulated seconds and runs as fast as the process can advance. Use `ros2 bag info survey-bag` to inspect the closed log or `ros2 bag play survey-bag` to replay it. The in-process recorder captures every frame, while live subscribers can miss frames during discovery.

## Architecture

```mermaid
flowchart LR
    YAML[Scenario YAML and seed] --> Loop[C++ survey loop]
    Coordinator[Coordinator: task owners and separation] <--> Loop
    Planner[Planner: outbound and home routes] <--> Loop
    Behavior[Behavior: mission state and commands] <--> Loop
    Sim[Simulator: step, pose and crash] <--> Loop
    Loop --> Node[ROS 2 launch and recorder]
    Node --> Bag[(SQLite3 CDR bag)]
    Bag --> Tests[Launch test assertions]
    Bag --> Analysis[Analysis CLI]
    Analysis --> Outputs[Trajectory plot, metrics and event report]
```

| Area | Repository and integration evidence |
| --- | --- |
| C++17 simulation | [Simulator](https://github.com/SungHyunC/fieldfleet-sim) advances each vehicle at fixed intervals. The launch tests check that a crashed vehicle's pose freezes on the configured tick. |
| Grid planning | [Planner](https://github.com/SungHyunC/fieldfleet-planner) supplies four-neighbor A* outbound and home routes. Tests check the entire sampled movement segment against forbidden rectangles. |
| Mission behavior | [Behavior](https://github.com/SungHyunC/fieldfleet-behavior) consumes pose, route availability and task events. Tests follow transitions through takeoff, survey, hold, return and touchdown. |
| Multi-vehicle coordination | [Coordinator](https://github.com/SungHyunC/fieldfleet-coordinator) owns the task catalog and measures pairwise 3D separation. Tests account for every cell on each tick and compare alerts to distances calculated from recorded poses. |
| Bag analysis | [Analysis](https://github.com/SungHyunC/fieldfleet-analysis) reopens the closed SQLite3 artifact and creates the plot, CSVs, and Markdown report. The integration checks events, summary rows, report identity and plot decoding. |
| ROS 2 integration and CI | [Scenarios](https://github.com/SungHyunC/fieldfleet-scenarios) launches the recorder, uses the four C++17 libraries directly, and verifies the recorded output in [seeded CI](https://github.com/SungHyunC/fieldfleet-scenarios/actions/workflows/integration.yml). |

Each vehicle turns before translating and moves at most one cardinal cell per tick. The seed sets each vehicle's movement cadence in ticks. Crash and closure ticks come from YAML. The coordinator owns queues, while each behavior instance receives one active assignment. The adapter replans from the current pose and applies the first waypoint to both outbound and return travel. It stops a planned move if that destination becomes blocked before the move.

The recorder writes one `std_msgs/msg/String` JSON fleet frame per tick on `/fieldfleet/frames` using ROS 2 CDR and SQLite3. Coordinates are local east, north, and up in metres. The JSON includes the [analysis package's v1 fields](https://github.com/SungHyunC/fieldfleet-analysis/blob/5597d5be7daed25bffe7e69fb10142b35b18746c/docs/frame-contract.md) and adds task ownership, cycle status and temporary closures. Simulation time starts at zero and bag timestamps use a fixed one-second offset.

## Scenario verification

| Scenario | What the launch tests verify |
| --- | --- |
| [Baseline](scenarios/baseline.yaml) | All nine tasks complete. Three healthy drones return through the corridor and land. A duplicate run at the same seed produces identical CDR messages and timestamps. |
| [Crash](scenarios/crash.yaml) | Drone 1 freezes on tick 20. Its unfinished tasks transfer on that tick, completed cells stay complete, and both survivors land. |
| [Blocked corridor](scenarios/blocked.yaml) | The only corridor closes at 1.5 s. All three drones hold their pose until it reopens at 5.5 s, then resume and finish. |
| [Proximity](scenarios/proximity.yaml) | Drones 0 and 1 share a cruise altitude and trigger an airborne alert below the 2.5 m threshold. The survey still finishes. |

Tests also verify a forced deadline. The node closes a two-frame bag, writes an `incomplete` terminal frame, and exits with code `2`. The normal launch reports a nonzero result if the node exits unsuccessfully. See the [launch tests](test/test_survey_launch.py) and [artifact checks](scripts/check_analysis.py).

The analysis CLI measured the following simulated times and sampled minima. All 12 runs completed nine of nine tasks. Seeds 7, 42, and 101 produced distinct pose traces for each scenario. The [workflow artifacts](https://github.com/SungHyunC/fieldfleet-scenarios/actions/workflows/integration.yml) contain each bag, plot, and report.

| Scenario | Seed 7 elapsed | Seed 42 elapsed | Seed 101 elapsed | Minimum separation |
| --- | ---: | ---: | ---: | ---: |
| Baseline | 25.5 s | 33.5 s | 43.5 s | 4.0 m |
| Crash | 25.5 s | 33.0 s | 43.5 s | 4.0 m |
| Blocked corridor | 29.5 s | 38.0 s | 48.0 s | 4.0 m |
| Proximity | 25.5 s | 33.0 s | 43.5 s | 2.0 m |

The crash runs had two, three, and two reassignments for seeds 7, 42, and 101 respectively. The proximity runs had one, one, and two threshold entries in the same seed order. The plan-view image is the analyzer's original seed-42 crash PNG. Its 67 frames record 134 m of cumulative sampled fleet travel.

## Debugging the recovery

After the seed-42 run, select the crash tick from the exported event timeline.

```bash
awk -F, '$3 == 20 && ($6 == "crash" || $6 == "reassignment")' \
  results/seed-42/analysis/crash/events.csv
```

The crash row records drone `1`, simulation time `10.0` s and bag stamp `11000000000` ns. The next three rows transfer tasks `1`, `4`, and `7` to drone `0`. The failed drone stays at `(7, 1, 8)` m and retains no task. The survivors land at their pads after all nine tasks complete. Use `summary.csv` for the run totals and the report for the ordered event timeline.

## Source snapshots

The default build requires only this checkout. [The lock manifest](vendor/lock.json) records each sibling repository, its exact commit and SHA-256 for each allowed file. The snapshot contains CMake library sources and the Python analysis package with its packaging metadata. `python3 scripts/vendor_sources.py verify` checks file allowlists and hashes offline. `python3 scripts/vendor_sources.py refresh` fetches each upstream `main` using your existing Git access and copies files directly from the commit blobs.

To use already-cloned siblings, set `FIELDFLEET_SIBLING_ROOT=/path/to/siblings` when running `scripts/reproduce.sh`. The offline verifier checks that every checkout and its allowlisted files match the pins before building and installing. `-DFIELDFLEET_SIBLING_ROOT=/path/to/siblings` selects the override for CMake-only builds. CI builds from the checked-in snapshot.

## Scope and limitations

The demo models discrete movement, fixed altitude lanes, ideal telemetry, static pads, and a flat synthetic grid. The separation monitor includes landed vehicles until the run ends, removes failed vehicles at the crash tick, and alerts only on threshold entry. It supplies sampled measurements without predictive avoidance. The planner checks static occupancy and the scripted corridor. A custom closure must leave every occupied cell free when it takes effect. The simulator uses a single sortie and permanently freezes a failed vehicle. The mission stops at its configured tick limit when coverage or landing cannot finish.
