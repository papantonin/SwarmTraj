# SwarmTraj

Coordinated 3D trajectory planning for fixed-wing UAV swarms.

![Python 3.12+](https://img.shields.io/badge/Python-3.12%2B-3776AB?logo=python&logoColor=white)
![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus&logoColor=white)
![3D planning](https://img.shields.io/badge/Planning-3D-0f766e)
![PX4 / Gazebo SITL](https://img.shields.io/badge/PX4%20%2F%20Gazebo-SITL-7c3aed)

<table>
  <tr>
    <th width="50%">Mission planning</th>
    <th width="50%">PX4 / Gazebo simulation</th>
  </tr>
  <tr>
    <td width="50%">
      <a href="docs/images/planner.png"><img src="docs/images/planner.png" alt="Python mission editor showing four aircraft, a shared target and three static obstacles, with the physical C++ planner selected" width="100%"></a>
    </td>
    <td width="50%">
      <a href="docs/images/gazebo.png"><img src="docs/images/gazebo.png" alt="Gazebo simulation showing the four-aircraft scenario, colored 3D spatial references and three obstacles" width="100%"></a>
    </td>
  </tr>
</table>

Prepare the fleet mission in the editor, then inspect it in native PX4/Gazebo
SITL. Colored lines in Gazebo show planned spatial references. Click either
screenshot to view it at full resolution.

## Overview

SwarmTraj plans coordinated 3D missions for fixed-wing UAV fleets from one shared
initial snapshot. The native simulator runs the complete planner independently
for each aircraft from the same snapshot and seed. After the results agree,
each aircraft follows its own trajectory using only its own state and clock.
Python handles the interface, orchestration and visualization. C++20 runs
physical planning and local flight execution. A separate adapter connects to
PX4/Gazebo SITL experiments.

## Features

- **3D flight dynamics** — coupled point-mass dynamics with airspeed, bank,
  thrust, drag and flight-envelope checks.
- **Multi-aircraft coordination** — reproducible candidate generation and bounded
  joint selection replicated in one process per simulated aircraft.
- **Robust separation checks** — full-horizon XYZ checks with tracking-error and
  clock-uncertainty margins.
- **Obstacle avoidance** — static boxes and cylinders, routing proposals and
  integrated clearance validation.
- **Offline execution** — self-contained per-aircraft plans, local tracking and
  reproducible simulation replay.
- **PX4 / Gazebo SITL** — isolated single-aircraft and four-aircraft experiments
  with native autopilots and aerodynamic simulation.

## Quick start

Requires Linux, Python 3.12+, a C++20 compiler, CMake 3.20+ and Python development
headers. The desktop editor also needs a Matplotlib GUI backend, such as Tk
(`python3-tk` on Ubuntu).

From the repository root, install the trajectory tools and build/check the
required native engine:

```bash
bash scripts/setup.sh --trajectory
```

Launch the four-aircraft demonstration:

```bash
.venv/bin/python examples/trajectory_3d.py
```

The editor opens in **Mission** view. Position the aircraft and target, then
select **Launch mission** to calculate trajectories and open the 3D playback.
Planning and local flight calculations use C++; Python provides the interface
and independent observation. This demo does not require PyBullet, PX4 or Gazebo.
To run the Gazebo workflow pictured above, follow the
[PX4/Gazebo setup](docs/gazebo_editor.md) and
[four-aircraft example](docs/gazebo_fleet.md).

## How it works

```mermaid
flowchart LR
    G[Generate candidates] --> V[Validate trajectories]
    V --> S[Select compatible plans]
    S --> E[Execute own plans]
```

Individual trajectories are validated before joint selection. Selection includes
independent full-horizon separation and clearance rechecks before execution.

## Current limitations

- Production supports coupled 3D physical planning; planar/geometric legacy
  modes are retired. The illustrative point-mass model has no calibrated
  aircraft aerodynamics or 6-DoF attitude dynamics.
- Finite candidate catalogs and bounded search can miss feasible solutions.
- Numerical validation depends on the model, tracking and clock assumptions;
  RK4 integration error is not certified.
- Obstacles are static; live fleet replanning and reactive onboard obstacle
  avoidance are not implemented.
- The PX4/Gazebo adapter currently supports one or four aircraft. Its spatial
  missions do not retain the planner's timing or separation claims.

## Documentation

| Topic | Guides |
|---|---|
| Installation | [New-machine setup and troubleshooting](docs/installation.md) |
| Usage and parameters | [3D trajectories](docs/trajectory_3d.md) · [Mission editor](docs/scenario_editor.md) |
| Coordination and physics | [Architecture](docs/architecture.md) · [Flight model](docs/flight_model_3d.md) |
| JSBSim maneuver experiments | [Single-aircraft trim and hold bench](docs/jsbsim_maneuvers.md) |
| Civil survey controller interface | [Timed trajectory input and simulation evidence](docs/trajectory_controller.md) |
| Aircraft configuration | [Custom physical parameters and JSON profiles](docs/aircraft_profiles.md#configure-your-own-powered-fixed-wing-aircraft) |
| C++ backend | [Defaults and installation](docs/planner_defaults.md) · [Native kernel and benchmarks](docs/native_kernel.md) |
| Validation and trials | [Scenario campaigns](docs/scaling_campaign.md) · [Flight-envelope validation](docs/flight_envelope_validation.md) |
| PX4 / Gazebo | [Editor and setup](docs/gazebo_editor.md) · [Four-aircraft experiment](docs/gazebo_fleet.md) |
| Reference | [All documentation](docs/README.md) · [Scripts, tests and examples](scripts/README.md) |
| License | [Apache License 2.0](LICENSE) · [Attribution and notices](NOTICE) |
