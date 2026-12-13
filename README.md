# FieldFleet Scenarios

FieldFleet runs a civilian land survey on a synthetic grid. Three simulated drones take off, follow A* waypoints around a forbidden rectangle, survey nine cells, and land at their assigned pads. A crash variant redistributes unfinished cells to the survivors. A second variant closes the only corridor for four simulated seconds to exercise the mission state machine's hold and resume behavior.

## Quick start

Use Ubuntu 24.04 with [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) installed, or use the official `ros:jazzy-ros-base-noble` container. From a clean checkout, the scripts install the extra packages, build the demo, run the four launch tests, and analyze the resulting bags.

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

`scenario` accepts `baseline`, `crash`, `blocked`, or `proximity`. Set `scenario_file` to run a custom YAML. Pass a new directory for `bag_dir`. The simulation samples every 0.5 simulated seconds and runs as fast as the process can advance. To inspect or replay the complete stream, use the closed bag.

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

## Source snapshots

The default build requires only this checkout. [The lock manifest](vendor/lock.json) records each sibling repository, its exact commit and SHA-256 for each allowed file. The snapshot contains CMake library sources and the Python analysis package with its packaging metadata. `python3 scripts/vendor_sources.py verify` checks file allowlists and hashes offline. `python3 scripts/vendor_sources.py refresh` fetches each upstream `main` using your existing Git access and copies files directly from the commit blobs.

To use already-cloned siblings, run `python3 scripts/vendor_sources.py verify --upstream-root /path/to/siblings` and pass `-DFIELDFLEET_SIBLING_ROOT=/path/to/siblings` to CMake. The offline verifier checks that each checkout and its files match the pins. CI builds from the checked-in snapshot.

## Scope and limitations

The demo models discrete movement, fixed altitude lanes, ideal telemetry, static pads, and a flat synthetic grid. The separation monitor reports sampled distance and alerts at threshold entry. It does not issue avoidance commands or predict proximity between samples. The telemetry captures grid range and the full sampled segment is checked against rectangular boundaries in the bundled scenarios. The demo uses a single sortie and permanently freezes a crashed vehicle. The mission stops at its configured tick limit when coverage or landing cannot finish.
