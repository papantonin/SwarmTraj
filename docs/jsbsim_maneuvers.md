# JSBSim maneuver bench

This standalone bench compares steady flight in JSBSim and in the SwarmTraj
point-mass equations. It also measures single-aircraft transitions between
selected flight conditions.

## Model and setup

The optional dependency pins JSBSim 1.3.3. Its upstream wheel supplies the
[stock Cessna 172P model](https://github.com/JSBSim-Team/jsbsim/blob/v1.3.3/aircraft/c172p/c172p.xml),
the IO-320 engine and the fixed-pitch propeller. The bench records SHA-256
fingerprints of all three files and the runtime version. The aircraft XML
describes an illustrative model based on public data and assumptions.

The public [Rascal 110 model](https://github.com/ThunderFly-aerospace/FlightGear-Rascal/blob/add3958a81a7e9676f83859b8bf564377ecbbe03/Rascal110-JSBSim.xml)
was also loaded at its pinned revision. The default solver failed to find
longitudinal equilibrium in the initial probes with its electric propulsion
configuration, so the C172P serves as this bench's model. The
[Rascal characterization bench](#rascal-110-characterization) treats the
electric propulsion trim separately.

```bash
.venv/bin/python -m pip install -e '.[jsbsim]'
.venv/bin/python scripts/validate_jsbsim_maneuvers.py \
  --output results/jsbsim-maneuvers/c172p.json
```

Use a new output path for each run. To run a subset, pass for example
`--cases level turn descent`.

## Comparison and acceptance

Each trial starts with a fresh JSBSim instance at 100 m altitude and 44 m/s
total airspeed in still air. The fixtures request level flight, a 20-degree
level turn, a 3-degree descent and a 22-degree descent. After
[JSBSim trim](https://jsbsim-team.github.io/jsbsim/python/FGTrim.html)
converges, the bench runs the simulator for three seconds at 100 Hz with the
trim inputs held. It checks the maximum deviation from the requested airspeed,
flight-path angle and bank. The respective limits are 0.25 m/s, 0.3 degrees and
0.5 degrees.

The reduced calculation uses SwarmTraj's existing trim and derivative
functions. It uses the fixture's initial mass, density and wing geometry,
the XML's zero-lift drag coefficient of 0.027 and an assumed Oswald efficiency
of 0.8. The latter is an input to the reduced approximation. Force differences
are reported without fitting the polar to the trim results. The report includes
JSBSim incidence, sideslip, control-surface deflections, throttle, and forces
normalized by weight.

The negative control expects the trim solver to fail for this specific steep
descent request. The reduced calculation also reports the extra drag it would
require at constant speed. A failed trim is a result for the solver and inputs
used here. The bench returns exit code 2 for an unmet expectation.

In the first run, all three positive cases held. JSBSim measured 4.65 degrees
per second in the turn and -2.30 m/s vertical speed in the shallow descent.
At level trim, predicted drag divided by weight was 0.085 for the reduced
model and 0.101 for JSBSim. These comparisons characterize the selected
models and conditions. Full-trajectory tracking, multi-aircraft separation
and validation against measured aircraft data require separate experiments.
See the [individual JSBSim replay](#individual-trajectory-replay) for the next
level of simulation.

## Transitions

```bash
.venv/bin/python scripts/validate_jsbsim_maneuvers.py \
  --cases turn_entry turn_exit descent_recovery \
  --output results/jsbsim-maneuvers/c172p-transitions.json
```

The three requests enter a 20-degree bank from level flight, return from that
bank to level flight, and recover from a 3-degree descent to level flight.
Each run starts at the source trim. A separate JSBSim instance calculates the
destination trim. Over five seconds the bench smoothly blends the bank and
flight-path references and the corresponding trim commands. Feedback uses the
simulated aircraft's own airspeed, bank, flight-path angle, roll rate and pitch
rate. The feedback gains are specific to this C172P bench.

The run lasts 15 seconds at 100 Hz. It passes when it settles within 0.5 m/s of
the destination airspeed, 0.5 degrees of the destination flight-path angle,
and 1 degree of the destination bank for at least the last two seconds. The
report retains the full sampled trace, minimum altitude, peak lift divided by
weight, peak absolute sideslip and command clipping counts. It also integrates
the vertical speed implied by the reference slope at the requested airspeed.
This supplies a kinematic altitude comparison for the transition.

| Transition | Settling time | Maximum drop below initial altitude |
|---|---:|---:|
| Turn entry | 6.27 s | 0.00 m |
| Turn exit | 6.05 s | 0.20 m |
| Descent recovery | 5.46 s | 9.18 m |

In the descent recovery run, the reference lost 5.77 m of altitude and the
simulated peak lift was 1.053 times the aircraft weight. Command clipping
counts were zero in all three runs. The measured values describe these
specific C172P transitions and this bench controller.

## Individual trajectory replay

```bash
.venv/bin/python scripts/validate_jsbsim_replay.py \
  --output results/jsbsim-replay/c172p-nominal

.venv/bin/python scripts/validate_jsbsim_replay.py \
  --mission results/jsbsim-replay/c172p-nominal/mission.json \
  --tracking-limit 6 \
  --output results/jsbsim-replay/c172p-strict
```

The first command generates a point-mass trajectory with the native planner,
then replays its frozen reference with the stock C172P JSBSim model. The
[illustrative C172P planning profile](../examples/aircraft/c172p_jsbsim_approx.json)
declares an approximate envelope for this experiment. The demonstration uses a
12 m spatial tracking limit, a 30 m passage sphere and a 2-degree descent.
The full 200 s reference includes initial loiter, transit, descent, passage,
recovery and onward flight.

The replay starts at a JSBSim trim computed from the initial reference.
A local controller advances one 6-DoF instance at 50 Hz in still air,
using its own reference and simulated measurements. JSBSim positions use
a common frame tangent to the WGS84 equator, with north and east as X and Y
and altitude above mean sea level as Z. The observer evaluates the actual
positions at the same times as the archived reference.

The report requires the full horizon, sampled 3D tracking within the mission
bound, and sampled compliance with the profile's physical envelope. It also
checks obstacle clearance under the speed bound when obstacles are present,
passage after departure and by the applicable deadline, the specified descent
angle, any assigned approach sector, and agreement within 0.75 s between the
actual and nominal first samples inside the passage sphere. This is an
individual simulation result under the declared model, clock and still-air
assumptions.

`--mission` reads a previously validated mission with the same common C172P
profile and verifies its hash. `--drone-id` selects one aircraft from the
archive. The individual results and original mission are stored in separate
JSON files in the new output directory. A failed replay keeps those outputs
and returns exit code 2. The second command is a negative check on the same
flight. It sets a stricter 6 m tracking threshold while preserving the mission.

In the initial nominal run, peak tracking error was 11.12 m and the 95th
percentile was 3.45 m. The first passage sample was 40.92 s for both
trajectories and the observed descent angle was 2.00 degrees. The strict run
failed the tracking check and reproduced the same trace.

## Synchronized fleet replay

```bash
.venv/bin/python scripts/validate_jsbsim_replay.py --fleet \
  --output results/jsbsim-replay/c172p-fleet-nominal
```

The demonstration places four C172Ps at staggered initial positions and runs
replicated SwarmTraj planning. The same command with `--mission PATH` replays
all plans from an existing hash-verified archive that uses the common
experimental C172P profile.

One JSBSim instance and one local controller advance each aircraft. The driver
advances every instance by 20 ms before observing the next fleet sample. Each
controller reads its own reference and state. The observer checks each
individual replay and all aircraft pairs from t=0 to the common horizon,
including time after every passage. Both sets of checks must pass.

For each pair, the report records the minimum same-time sampled centre
distance and the time it occurred. The conditional surface-clearance lower
bound subtracts both enclosing radii and half a sample interval times the sum
of the ground-speed bounds. Sampled ground speeds must stay within those
bounds for the pair to pass. Between-sample coverage is conditional on the
speed bounds holding throughout each step.

The four-aircraft run lasted 200 s with 10,001 samples per aircraft. All six
pairs passed. The smallest sampled centre distance was 611.23 m and the
corresponding conditional surface-clearance bound was 598.23 m. The largest
individual tracking error was 11.86 m for a 12 m bound. This is a widely
spaced, still-air simulation. It exercises full-horizon fleet evaluation on
the selected model and controller. Close-spacing scenarios require separate trials.

## Interactive 3D replay

Open an individual or fleet report produced by `validate_jsbsim_replay.py`
or a new `validate_jsbsim_progression.py` run.
The viewer reads the saved samples and works with accepted and rejected runs.
It uses the Matplotlib dependency from the `trajectory2d` extra.

```bash
.venv/bin/python scripts/view_jsbsim_replay.py \
  results/jsbsim-replay/c172p-fleet-nominal/replay.json --speed 4
```

The dashed line shows the requested path and the solid line shows the JSBSim
flight. Rotate the scene with the mouse. **Lecture** (play) starts the replay,
and **Pause** pauses it. **Temps (s)** (time in seconds) seeks through the full
report. **Écart maximal** (maximum error) pauses at the largest sampled spatial
error over the displayed aircraft. Use `--drone-id ID` to focus on one aircraft
or `--snapshot PATH.png` to export that frame without opening a window.
**Suivre** (follow) shows a moving close-up of the aircraft with the largest
error over the replay. **Vue d'ensemble** (overview) restores the full scene.
Use `--close-up` to open or export the close-up directly.

New traces record the measured pitch and true heading alongside the existing
bank angle. The viewer orients a stylized, enlarged aircraft silhouette from
these three angles. A report bound to model `x8` uses a flying-wing outline.
Historical traces with only the bank angle use position markers and retain
their original path data. The view uses the recorded simulation coordinates
and samples, including those after target passage.

## Wind replay

`--wind-ne NORTH EAST` sets the horizontal wind vector in m/s in the local
north/east frame. Components indicate the direction of flow. The simulator
starts at the original calm trim, increases the wind smoothly for five seconds,
then keeps it constant. Every aircraft sees the same wind. The observer records
the wind read back from JSBSim at every sample, while the controllers receive
only their local aircraft measurements. The implementation uses the
[JSBSim wind properties](https://jsbsim-team.github.io/jsbsim/classJSBSim_1_1FGWinds.html).

Use the same mission file to compare wind cases without replanning.

```bash
.venv/bin/python scripts/validate_jsbsim_replay.py --fleet \
  --mission results/jsbsim-replay/c172p-fleet-nominal/mission.json \
  --wind-ne 1 0 --output results/jsbsim-replay/c172p-wind-north-1
```

The replay retains the original tracking and physical envelope limits.
It checks the flight-path angle relative to the air. Ground speed is checked
against the airspeed cap plus the maximum horizontal wind magnitude. The
observer uses that same ground-speed bound for the correction between samples
in its separation and obstacle-clearance checks.

The recorded 200 s campaign used one frozen four-aircraft plan.

| Wind direction and speed | Maximum 3D tracking error | Minimum conditional surface clearance | Replay |
|---|---:|---:|---|
| Calm | 11.86 m | 598.23 m | Pass |
| Toward north, 0.5 m/s | 11.87 m | 598.79 m | Pass |
| Toward north, 1 m/s | 11.91 m | 599.40 m | Pass |
| Toward north, 3 m/s | 13.92 m | 601.39 m | Rejected |
| Toward east, 2 m/s | 26.28 m | 597.46 m | Rejected |
| Toward west, 2 m/s | 28.80 m | 596.22 m | Rejected |

In all six cases, all six pairs passed the separation check. Rejections came
from individual tracking and vertical or thrust limits. The report stores
the specific checks for each aircraft.

### Wind estimation and compensation

Set `"wind_compensation": true` in the per-aircraft binding `settings`
for a `conventional` or `x8_level` replay. The controller subtracts the
horizontal air-relative velocity from the measured ground velocity.
It reconstructs the air-relative velocity from the aircraft's own
airspeed, angle of attack, sideslip and attitude. These are idealized
onboard measurements in the current JSBSim bench. A first-order filter
with a 1.5 s time constant starts at zero horizontal wind.

The controller subtracts the estimate from the desired ground velocity
to obtain its horizontal air heading and total airspeed request. The
airspeed setpoint is limited by the same planning profile. The controller
uses its own reference and measurements at each update. The observer
retains the simulator wind for evaluation. Each compensated report
includes the horizontal estimate, requested and bounded airspeeds,
estimation error and number of airspeed requests outside the profile.
The estimated wind uses north/east components in m/s, pointing in the
direction of flow.

Use the same saved mission and disturbance to compare both settings.
For example, the X8 at 3 m/s tailwind showed 23.26 m before compensation
and 9.02 m with compensation, satisfying the 10 m tracking limit.
The corresponding headwind improved from 23.41 m to 5.54 m, while its
2.09 m/s peak climb exceeded the existing 2 m/s limit. The observer
therefore retained the rejection. These are tracking experiments on
fixed ground references generated for the calm configuration.

## Rascal 110 characterization

```bash
.venv/bin/python scripts/validate_jsbsim_rascal.py --fetch-model \
  --output results/jsbsim-rascal/characterization.json
```

The optional tool downloads the Rascal flight model, electric motor,
propeller and license from the pinned ThunderFly revision. It verifies each
SHA-256 before use and caches the files under `results/jsbsim-models/rascal110`.
The C172P tools use the model supplied by the JSBSim wheel.

At 16 m/s and 120 m altitude, the Rascal bench solves a six-component
acceleration residual for level-flight equilibrium. During each evaluation
the rigid-body integrators are suspended individually while the propeller is
allowed to settle. The test restores the integrators and checks five seconds
of free flight with the computed inputs. The observed propeller speed was
3,058 rpm and the maximum altitude change during the hold was 0.00031 m.

An aircraft-specific bench controller then follows the same timed 40 s
straight reference in four conditions. The final case uses the same
deterministic gust as the third but introduces position updates at 10 Hz,
a 200 ms delay, a fixed 0.30 m bias and up to 0.15 m of bounded position
noise. Airspeed and attitude measurements are ideal. Sensor parameters
are illustrative assumptions. The observer computes position errors against
the simulated true trajectory.

| Conditions | Maximum 3D error | 95th-percentile 3D error | Maximum along-track time equivalent |
|---|---:|---:|---:|
| Calm, ideal measurements | <0.01 m | <0.01 m | <0.01 s |
| 2 m/s crosswind, ideal measurements | 0.90 m | 0.89 m | 0.06 s |
| Gust up to 3 m/s, ideal measurements | 4.98 m | 4.77 m | 0.31 s |
| Same gust, delayed and noisy position | 6.77 m | 6.62 m | 0.42 s |

Time equivalent is along-track position error divided by the 16 m/s
reference speed. The results characterize a straight simulated reference
with the specified controller. The following campaign extends the simulation
to generated references with turns, climb and descent.

## Generated Rascal trajectories and mixed fleets

```bash
.venv/bin/python scripts/validate_jsbsim_progression.py \
  --output results/jsbsim-progression/new-run
```

The campaign uses the cached, hash-verified Rascal model. It generates one
160 s Rascal reference with turns, descent, recovery and onward flight, then
generates 200 s references for mixed fleets of two and four. The mixed
missions use replicated native planning. Each simulated aircraft receives its
own profile and model. The bench selects the controller for that model, and a
common 50 Hz clock drives the individual and pair observations. The Rascal
starts from the validated 16 m/s, 120 m level trim. Its warm-up preserves the
JSBSim Earth clock and verifies the released starting position against t=0.

The campaign writes the original missions, replay traces and a compact
`summary.json`. The command returns 0 when all three calm references pass
their replay checks. Wind cases and the more demanding initial turn remain
in the report, including failed checks. The controller gains and the
position-sensor and wind parameters describe the simulator fixtures.

New progression replays carry the standard individual or fleet replay
schema, the mission hash, simulation time grid, model and profile identities,
and wind settings. Open a file such as `replay-1-crosswind.json` or
`replay-4-calm.json` directly in the viewer.

For an older progression replay without a schema, pair it with its archived
mission. The adapter verifies the mission hash and creates a separate JSON
file with the viewer's schema and the recorded aircraft IDs. Missing
historical model or attitude metadata stays absent.

```bash
.venv/bin/python scripts/validate_jsbsim_progression.py \
  --historical-replay results/jsbsim-progression/simulation-only/replay-1-calm.json \
  --mission results/jsbsim-progression/simulation-only/mission-1.json \
  --output results/jsbsim-progression/historical-1-calm-view.json
.venv/bin/python scripts/view_jsbsim_replay.py \
  results/jsbsim-progression/historical-1-calm-view.json
```

See the [simulation wind qualification design](jsbsim_wind_qualification.md)
for the proposed qualification gate and a single-aircraft replay comparison.

| Size and conditions | Peak tracking error | Result |
|---|---:|---|
| One Rascal, calm | 8.67 m | Pass |
| One Rascal, gusts to 0.5 m/s | 9.28 m | Pass |
| One Rascal, same weak gusts and delayed position | 19.76 m | Individual rejection |
| One Rascal, same weak gusts with position-age compensation | 10.42 m | Tracking rejection |
| One Rascal, crosswind at 2 m/s | 9.23 m | Passage-angle rejection |
| One Rascal, gusts to 3 m/s | 15.42 m | Individual rejection |
| One Rascal, same gusts and delayed position | 17.12 m | Individual rejection |
| Mixed fleet of two, calm | 11.12 m | Pass |
| Mixed fleet of four, calm | 11.86 m | Pass |
| Mixed fleet of four, gusts to 3 m/s | 24.14 m | Individual rejection |

The planning bounds in these fixtures are 10 m for the single aircraft and
12 m for the mixed fleet. The reported tracking errors describe these trials.
All six mixed-fleet pairs pass the calm check with a minimum conditional
surface clearance of 288.32 m. In a separate closer Rascal and C172P fixture,
the minimum sampled centre separation is 60.12 m during initial holding.
The sharper-turn Rascal case fails the sampled vertical acceleration check
in calm air. Position-age compensation extrapolates from the timestamped
position using the aircraft's own ideal velocity measurements in the bench.
It improves tracking with the delayed position feed. The 10 m check still
rejects this trial.

The campaign also records planner outcomes for three seeds at each fleet
size and for separate search-budget and unreachable-horizon controls.
The simulated readiness gate exercises nominal agreement, a late calculation,
a missing acknowledgement and unavailable agreement. The measured
four-aircraft planning time was 2.37 s on the desktop in the recorded
campaign. This exceeded the 2.35 s readiness deadline and the gate rejected
activation. An offline point-mass analysis enumerates the
16 possible combinations of continued original holding and plan following for
this four-aircraft fixture. It evaluates pair margins over the complete
horizon. This is evidence about the specified branches in the model.
Distributed radio operation, availability of a safe contingency on the
physical fleet, hardware timing and flight qualification require their own
evidence.

## Per-aircraft model bindings

With a validated mission archive, pass `--bindings` to select the model and
adapter explicitly for every aircraft ID. This accepts a common planning
profile or complete per-ID profiles. The replay checks the mission hash,
reconstructs the archived plans, and checks the planning profile fingerprints
and listed model assets before starting simulation.

```bash
.venv/bin/python scripts/validate_jsbsim_replay.py --fleet \
  --mission path/to/mission.json \
  --bindings examples/scenarios/jsbsim_c172_mix_bindings.json \
  --output results/jsbsim-bindings/new-replay
```

The [C172P/C172R example](../examples/scenarios/jsbsim_c172_mix_bindings.json)
assigns the C172R planning profile to aircraft 0 and the C172P profile to
aircraft 1. Use a mission with the same IDs and profiles or provide the
matching bindings for your mission. Use `--drone-id ID` to replay one member
of the archive. Without `--bindings`, the launcher uses its C172P demonstration
interface.

Each binding specifies the drone ID, SwarmTraj profile SHA-256, JSBSim model
name, adapter, model root, asset fingerprints and adapter settings. Set the
root to null for JSBSim's bundled data or specify an external root relative
to the bindings JSON file. List the XML and all engine, propeller and system
files on which the model depends. The report records the verified
fingerprints and adapter settings for the aircraft replayed.

The `conventional` adapter assumes normalized throttle, elevator, aileron
and rudder inputs with the standard JSBSim properties used by the bench
observer. The `rascal_level` adapter uses the pinned electric Rascal model
and its verified level trim. An aircraft with different actuator, sensor or
initialization interfaces requires an additional adapter. Profiles remain
independent inputs to the fixed-wing planner.

The bundled [C172R model](https://github.com/JSBSim-Team/jsbsim/blob/v1.3.3/aircraft/c172r/c172r.xml)
uses the same conventional adapter as the C172P. With the C172P controller
settings, the C172R climbed at 3.43 m/s in the demonstration and the observer
rejected it against the 3 m/s limit. With a C172R-specific climb command
fraction in the binding, the same archived plan replayed individually and
with the C172P. The observed C172R maximum was 2.97 m/s, and the largest C172R
tracking error was 9.53 m against the 12 m limit. An archived Rascal/C172P
mission also passed through the binding interface. These trials used still
air and the experimental controllers.

### Roll tracking

The optional `roll_rate_feedforward` setting adds a normalized aileron
contribution proportional to the bank rate of the frozen reference
in rad/s. It defaults to zero. Each conventional binding can set its own
gain. The contribution acts alongside the existing bank feedback and
actuator bounds. The observer still checks the measured roll rate,
three-dimensional tracking, passage, obstacle clearance and pair separation.

On the same 200 s C172R/C172P archive in still air, the example binding
reduced peak tracking error from 9.53 to 5.93 m for the C172R and from 11.86
to 6.76 m for the C172P. Both completed the passage on the same sample as
their references. A C172R gain of 0.70 reduced its peak tracking error to
4.64 m and was rejected at 26.18 degrees per second, above the 25-degree
per second roll limit. The archive replay with 1 m/s northward wind remained
a rejection because the C172R exceeded its 3 m/s climb limit.

A separately planned still-air mission with a 30 m radius cylinder at
`(430, 1500)` from 0 to 160 m altitude passed. Its minimum conditional
surface clearance was 42.34 m to the obstacle and 597.54 m between
aircraft. These results describe the tested bindings and scenarios.

### Vertical tracking

The replay trace includes the point-mass reference flight-path angle and its
vertical speed. The conventional controller also reports the ground
flight-path angle commanded during the preceding 20 ms step and the vertical
speed implied by that angle at the measured ground speed when it issued the
command. The observer compares the aircraft's measured vertical speed with
its planning profile limits.

In the C172R baseline replay with a 1 m/s northward wind, the peak climb at
51.70 s was 3.024 m/s. At that sample the plan specified 2.550 m/s and the
applied command implied 1.791 m/s. The example binding now sets the C172R
climb command fraction to 0.56 instead of 0.60. On the same archived plan
and wind, the peak climb was 2.908 m/s against the 3 m/s profile limit.
The maximum C172R tracking error increased from 5.92 to 6.01 m within its
12 m bound. The mixed fleet passed its passage and separation checks.
The still-air replays also passed, including the mission with the cylinder.
These observations support the selected controller setting for the tested
conditions.

## Skywalker X8

```bash
.venv/bin/python scripts/validate_jsbsim_x8.py --fetch-model \
  --output results/jsbsim-replay/x8-run
.venv/bin/python scripts/view_jsbsim_replay.py \
  results/jsbsim-replay/x8-run/flight/replay.json --close-up
```

The optional fetch verifies the Project AirSim aircraft and electric motor
and the JSBSim 1.3.3 direct thruster by SHA-256. The cache keeps the
pinned source and a separate derived aircraft XML. The derived file
uses the inertias from Løw-Hansen et al., Table 1, and the wind-tunnel yaw
response to differential elevon deflection from Gryte et al., Table V. It
also disables the upstream CSV output. The source and effective model hashes
are recorded in the bindings.
[Pinned source XML](https://github.com/iamaisim/ProjectAirSim/blob/64f9e85a6492652ab2e7b0889c04f708f3d9c7eb/core_sim/jsbsim/models/aircraft/x8/x8.xml) ·
[Inertia measurements](https://elib.dlr.de/212985/1/s13272-025-00816-3.pdf) ·
[Wind-tunnel coefficients](https://www.fossen.biz/publications/2018%20Gryte%20et%20all%20ICUAS.pdf)

The X8 XML reads pitch and roll commands directly. The `x8_level` adapter
trims angle of attack, pitch command and throttle by solving the longitudinal
acceleration residuals and checking all six acceleration components at the
requested start. The adapter scales the direct-thruster input to an
illustrative 22 N maximum. This represents a simple thrust assumption for
the bench at cruise speeds. Propeller dynamics and installed propulsion
performance would require their own measurements. The planning profile
fits the simulated level-flight drag and declares its illustrative flight
limits separately.

The bench checks five seconds of free flight at 16, 20 and 23 m/s at 120 m.
It then saves a new point-mass mission, model bindings and the full JSBSim
flight. The 125 s still-air fixture includes initial climb, turns, descent
through the passage sphere and recovery. The maximum spatial error was
2.19 m against 10 m. Actual and reference passage both occurred at 41.80 s
with a simulated descent angle of 3.00 degrees. All standard replay checks
passed for this fixture. A replay of the same frozen mission with a 1 m/s
wind toward the east also passed, with a 2.74 m maximum spatial error.

The same archived mission and bindings can be used with
`validate_jsbsim_replay.py --mission PATH --bindings PATH` for repeated
trials. The X8 adapter accepts only level starts at 16–23 m/s. These
results are single-aircraft simulation evidence for the declared model.

### X8 qualification campaign

```bash
.venv/bin/python scripts/validate_jsbsim_x8_campaign.py \
  --mission results/jsbsim-replay/x8-rejeu-3d/mission.json \
  --bindings results/jsbsim-replay/x8-rejeu-3d/bindings.json \
  --output results/jsbsim-x8-campaign/new-run
```

The full campaign uses the cached X8 and Rascal files. It writes one summary
with the frozen-mission wind matrix, thrust-cap sensitivity, alternative
single-aircraft starts, two- and four-aircraft X8 fleets, a mixed X8/Rascal
fleet and a mismatched-profile rejection probe. The sensitivity runs lower
the X8 actuator cap for simulation while retaining the original archive
and acceptance thresholds. All fleet trials include an ideal static cylinder.
The baseline and aligned fleet fixtures keep the same passage requirements.
They have different initial layouts and cruise altitudes, and the aligned
mixed case places the faster X8s in front. Their reports identify the
separate archives and preserve rejected cases.

The ordinary replay command also accepts `--gust-ne NORTH EAST`.
The vector sets the nominal flow direction and magnitude bound for the
deterministic gust waveform. The same 5-second start-up ramp applies.
See the [model onboarding procedure](jsbsim_model_onboarding.md) for reuse
with other aircraft.
