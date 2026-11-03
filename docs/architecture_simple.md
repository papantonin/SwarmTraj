# Simplified SwarmTraj architecture

Updated 2026-11-02. This overview shows the main data flow. See the
[detailed architecture](architecture.md) for component boundaries and checks.

```mermaid
flowchart TB
    Inputs["Python: mission preparation and aircraft JSON profiles"]
    Generate["C++: generate candidate trajectories"]
    Validate["C++: validate physics and obstacles over the full horizon"]
    Select["C++: select a compatible fleet plan and recheck separation"]
    Plans["Export: each aircraft receives its own plan and profile"]
    Local["C++ point-mass simulation: own-state and own-clock tracking"]
    Gazebo["Optional PX4/Gazebo: spatial adaptation and aircraft-specific model"]
    Results["Python: observation, 3D visualization and reports"]
    Inputs --> Generate
    Generate --> Validate
    Validate --> Select
    Select --> Plans
    Plans --> Local
    Plans --> Gazebo
    Local --> Results
    Gazebo --> Results
```

The two execution branches are alternatives, not consecutive steps. Python
handles configuration, orchestration and independent observation; C++ is the
only production planning and local point-mass execution engine.

Aircraft profiles parameterize the supported fixed-wing point-mass model.
They do not automatically create a compatible Gazebo airframe or PX4 controller.
The Gazebo experiments do not inherit the planner's timing and separation
claims. Every local controller uses only its own plan, measurements and clock.

The [printable Graphviz source](architecture_simple.dot) uses the same eight
blocks. Render PDF, SVG and PNG files from the repository root:

```bash
mkdir -p results/architecture-diagram
for format in pdf svg png; do
  dot -T"$format" docs/architecture_simple.dot \
    -o "results/architecture-diagram/architecture-simple.$format"
done
```

Generated illustrations remain in ignored `results/`. They describe the
architecture and are not flight-validation evidence.
