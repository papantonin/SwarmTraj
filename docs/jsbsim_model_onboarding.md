# Qualifying a fixed-wing model in SwarmTraj and JSBSim

SwarmTraj plans with a reduced fixed-wing profile. JSBSim replays the archived
plan with the declared flight-dynamics model and a local simulation controller.
The numerical results apply to the model, controller, environment and
conditions in the report.

## 1. Bind the planning profile and simulator assets

- Create an [SI aircraft profile](aircraft_profiles.md). Record the source
  for mass, wing geometry, drag, stall margin and actuator limits. Mark
  approximate values as illustrative. Include an enclosing radius when
  checking clearance for an aircraft with physical extent.
- Pin the aircraft XML and the full chain of file references. List each asset
  under its model-root-relative path with its SHA-256 digest. The validator
  uses the JSBSim 1.3.3 lookup order, including aircraft-local engine and
  system overrides. It rejects missing references, undeclared selected
  files, mismatched hashes, unsupported references, and paths outside the
  model root. Keep the model root unchanged from verification through
  execution. Use relative references without parent-directory traversal.
  Child aircraft and XML document type declarations are unsupported.
- Keep original assets and any derived files with their provenance and
  SHA-256 fingerprints. Include those provenance files in the binding when
  the model requires them. The [X8 bench](jsbsim_maneuvers.md#skywalker-x8)
  shows how to cache both forms.
- Use a [binding](jsbsim_maneuvers.md#per-aircraft-model-bindings) to attach
  the model and adapter to an aircraft ID and the exact planning profile
  fingerprint. A fleet binding must cover every aircraft in the archive.

## 2. Verify trim and controller behavior

Use the conventional adapter when the model has exactly one engine, consumes
its standard JSBSim properties and supports its trim procedure. Conventional
replay and the maneuver bench check the loaded engine count before trim.
For other model interfaces, add
an explicit adapter in `scripts/validate_jsbsim_replay.py`. Give the
adapter only the aircraft's own plan, own parameters and local measurements.
Verify actuator sign, units, saturation and observed motion on the simulator
bench. Check the equilibrium residuals and release the aircraft for a
free-flight hold at each initial condition you intend to support. Reject
unqualified starts before recording a trajectory replay.

Generate and archive a single-aircraft reference for the model. Include a
turn, descent, passage and recovery in the initial bench. Keep climb, bank,
load, tracking and passage requirements explicit. Re-run the same archive
in different wind conditions.

```bash
.venv/bin/python scripts/validate_jsbsim_x8_campaign.py --wind-only \
  --mission path/to/mission.json --bindings path/to/bindings.json \
  --output results/jsbsim-model-qualification/wind
```

The wind-only runner accepts any supported binding for a single-aircraft
mission. It runs calm, constant winds from the front and rear and both flow
directions across the initial heading at 1, 3 and 5 m/s, and two deterministic
gust cases. The directions are defined from the initial heading. The
constant vectors stay fixed in the world frame. Reports keep the same mission hash
and record all failed checks, maximum and 95th-percentile spatial tracking
error, maximum vertical error and sampled passage-time offset.

Extend the evidence with separately archived initial speeds and maneuvers.
Use any thrust sensitivity test to quantify the influence of a declared
simulation assumption. A lower test cap may reject a flight even when the
reference passed its planning checks. A planning search that finds no
candidate is recorded as such.

## 3. Qualify synchronized fleet scenarios

Generate a joint archive for two aircraft, then increase fleet size and
introduce a different airframe. Use a new archive for each distinct geometry
or mission requirement. Give each aircraft its own model binding.

```bash
.venv/bin/python scripts/validate_jsbsim_replay.py --fleet \
  --mission path/to/fleet/mission.json --bindings path/to/fleet/bindings.json \
  --output results/jsbsim-model-qualification/fleet
```

Require every individual aircraft and every pair to pass. Use a fixture
with known obstacles to exercise obstacle clearance. Record the closest
pair, the bound on surface clearance, the minimum conditional obstacle
clearance and the individual failures across the entire observation horizon.
The observer includes post-passage flight and uses the stated speed bounds
for between-sample coverage. Review rejected runs with the same 3D reader.

```bash
.venv/bin/python scripts/view_jsbsim_replay.py \
  results/jsbsim-model-qualification/fleet/replay.json
```

Retain the original archive, bindings, reports and a short table of
successful and rejected cases. Include an identity mismatch as an input
rejection check. Record the supported trim conditions, tested operating
conditions and model assumptions with the results.
