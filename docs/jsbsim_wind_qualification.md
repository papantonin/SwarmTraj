# Simulation-only wind qualification

## Proposed architecture

At designation time `t₀`, freeze the wind estimate used to construct the
qualification scenarios. Archive its issue and valid timestamps, provenance,
local coordinate frame, units, nominal north/east vector and uncertainty
set. Declare the spatial extent, time horizon and model of time variation
covered by that set, along with limits on estimate age. Bind this record
to the scenario matrix and mission hash so a later forecast update cannot
change the evidence attributed to the original run.

- **Forecast at designation.** The offline qualification harness uses the
  frozen estimate and uncertainty to enumerate declared scenarios. Include
  calm, headwind, tailwind, both crosswind directions, and applicable gust and
  sensor-error combinations. Directions are relative to a declared reference
  heading and the stored vectors point in the direction of flow.
- **Simulator truth.** The scenario specifies the injected wind field,
  including time variation and startup ramp. The observer retains injected
  and read-back wind on the simulation clock. The controller receives only
  its own allowed measurements.
- **Onboard estimate.** Each simulated controller that supports estimation
  derives its own wind estimate from timestamped local sensor data and
  records the estimate, sensor age and any request saturation. The observer
  can compare these against truth after the run. The forecast and injected
  wind remain independent of this estimate.

Predeclare the applicable envelope for each model, profile, controller and
sensor configuration. Keep the existing airspeed, vertical motion, load,
bank, roll-rate and actuator limits. Include the wind magnitudes, gradients
and temporal variation for which the declared scenarios are meant to be
representative. Record the mission, profile and model fingerprints and
controller settings with each result. A finite matrix covers its declared
cases and assumptions.

For each required scenario, evaluate the complete common horizon. Record
3D tracking error against the planned corridor, the first violation and
peak error, obstacle clearance, and the physical envelope and passage checks
applicable to the reference. For fleet simulations, use an observer with
independently evaluated pair separation, including model geometry and
between-sample motion bounds. Retain the offending pair, time and margin
for every separation failure. Ground-speed bounds must account for the
declared wind uncertainty. Keep corridor and separation results separately
auditable even when either rejects the run.

Require complete, traceable evidence for every declared case. Missing or
stale designation inputs, unavailable models, absent required traces,
technical errors and unresolved checks all fail the proposed gate. Retain
passing, rejected and missing cases in the same manifest, without changing
thresholds after seeing trial outcomes.

## Implemented bench comparison

The progression bench replays one frozen single-aircraft Rascal plan under
calm air, a 2 m/s headwind opposite its initial heading, and the existing
2 m/s eastward crosswind fixture. The initial reference heading is 0.1 rad
from north, making the crosswind approximately perpendicular. The common
five-second smooth ramp starts from the same verified calm trim. The observer
records simulated wind, actual position and the existing sampled acceptance
checks. The Rascal progression follower uses its original local measurements
and controller settings. This comparison checks tracking against the frozen
reference under prescribed disturbances. The [trajectory CLI](trajectory_3d.md#record-a-wind-forecast-at-designation)
can archive a forecast with the mission. Using that forecast to generate
trajectories, construct the uncertainty matrix and qualify the resulting
plans remains design work.

```bash
.venv/bin/python scripts/validate_jsbsim_progression.py \
  --output results/jsbsim-progression/wind-comparison
```

Use the `replay-1-calm.json`, `replay-1-headwind.json` and
`replay-1-crosswind.json` reports and their shared `mission-1.json`.
The campaign preserves completed rejections alongside accepted traces.

The JSBSim 1.3.3 run reported the following results at a 10 m tracking limit.
Passage time error is actual minus reference.

| Case | Peak 3D error | 95th-percentile 3D error | Passage time error | Outcome |
|---|---:|---:|---:|---|
| Calm | 8.67 m | 7.89 m | +0.04 s | Pass |
| 2 m/s headwind | 19.29 m | 18.41 m | +0.96 s | Rejected on tracking, vertical speed and passage timing |
| 2 m/s crosswind | 9.23 m | 8.40 m | −0.04 s | Rejected on passage angle |

## Standalone constant-wind physics bench

The bench holds a straight, level, northbound segment for 3 s at 100 m
initial altitude, sampled every 0.01 s. The isolated native point-mass
propagator uses 12 m/s true airspeed and a single level equilibrium command.
The optional stock JSBSim C172P check uses 44 m/s and holds the same calm-trim
throttle and surface commands in every case. The forecast serves only as a
comparison vector. Simulator initialization and propagation use injected wind.

Horizontal components are local north and east in m/s, positive in the
direction of flow. The native fixture maps north to X and east to Y with Z
up. JSBSim uses north/east/down in ft/s, converted with 0.3048 m/ft.
The closed-form displacement in metres is
`t * ((true_airspeed, 0) + injected_wind_ne)`.

| Case | Forecast (N, E), m/s | Injected (N, E), m/s | Native displacement (N, E), m |
|---|---:|---:|---:|
| Calm | (0, 0) | (0, 0) | (36, 0) |
| Headwind | (−2, 0) | (−2, 0) | (30, 0) |
| Tailwind | (2, 0) | (2, 0) | (42, 0) |
| Crosswind | (0, 2) | (0, 2) | (36, 6) |
| Mismatched forecast | (1, −1) | (0, 2) | (36, 6) |

The mismatched forecast predicts (39, −3) m in the native fixture. The
analytical displacement minus that forecast is (−3, 9) m in both models.
Each model gives the same measured displacement in the crosswind and
mismatched cases.

JSBSim initializes each instance in calm trim to establish the engine state.
The measured window starts after initializing the trim attitude and ground
velocity with the full constant wind already present. This avoids a wind
step applied to an unchanged ground velocity, which would change true
airspeed at startup. The report retains initial velocity, true airspeed and wind
read-back and includes the first sample in all error checks. The observer
integrates sampled north/east ground velocity by the trapezoidal rule in
the local frame. It checks both absolute displacement and the additional
drift relative to the calm run. The latter exposes wind-dependent differences
while the absolute comparison also includes small common trim drift.

Across all five cases, this workspace recorded the following maximum errors.
Horizontal errors use the Euclidean norm and altitude is measured relative to
the first sample.

| Metric | Native observed / limit | JSBSim 1.3.3 observed / limit |
|---|---:|---:|
| Horizontal displacement error | 3.07e−13 / 1e−9 m | 0.00406 / 1.0 m |
| True airspeed error | 0 / 1e−10 m/s | 0.000751 / 0.25 m/s |
| Altitude drift | 0 / 1e−9 m | 0.00306 / 0.5 m |
| Calm-relative wind drift error | — | 0.000190 / 0.25 m |
| Total wind read-back error | — | 7.35e−14 / 1e−9 m/s |

```bash
.venv/bin/python scripts/validate_constant_wind.py --jsbsim \
  --output results/constant-wind/report.json
./scripts/test.sh tests/test_constant_wind.py
```

Use a fresh output filename on repeat runs. Omit `--jsbsim` to run only the
native fixture. The combined JSON records the held commands, case results and
JSBSim model hashes. These limits apply to these short, uniform-wind physics
fixtures. Time-varying wind, gust response, tracking and separation are
outside the bench's scope.

## Wind forecast and ground-position prediction

The standalone comparison runs one physical trajectory per model and
scores both references against it. The bench uses a northbound, level
segment at 100 m initial altitude for 3 s, sampled every 0.01 s, with an
injected 2 m/s eastward wind and held controls. JSBSim 1.3.3
ran the stock C172P at 44 m/s nominal true airspeed. The native point-mass
fixture used 12 m/s. Both use local north/east components in m/s, positive
in the direction of flow.

The calm-air reference predicts a displacement of `(V * t, 0)` in metres.
The forecast reference adds `t * (wind_north, wind_east)`. The synthetic
version-1 WindForecast records use `world_xy` with X mapped to north and
Y to east, issue time −10 s, valid interval −5 to 60 s and uncertainty
radius 0.5 m/s. The comparison uses the forecast mean only. The calm
forecast row still uses the injected eastward wind.

The measured terminal displacement was (131.99916, 5.99603) m in JSBSim
and (36.0, 6.0) m to rounding in the native fixture. Both endpoints
exactly matched the original constant-wind bench reports. The native
and JSBSim held commands and every recorded physical sample matched
exactly across all three forecast runs. The horizontal terminal prediction
errors are Euclidean distances.

| Forecast (N, E), m/s | Native calm-air reference, m | Native forecast reference, m | JSBSim calm-air reference, m | JSBSim forecast reference, m |
|---|---:|---:|---:|---:|
| Nominal (0, 2) | 6.000 | <0.001 | 5.996 | 0.004 |
| Inaccurate (1, −1) | 6.000 | 9.487 | 5.996 | 9.483 |
| Calm (0, 0) | 6.000 | 6.000 | 5.996 | 5.996 |

The accurate forecast predicts the wind drift. The inaccurate forecast
predicts drift in the wrong direction and increases the JSBSim endpoint
error by 3.487 m. These are ground-position prediction errors. The flight
dynamics and frozen control commands produce the same physical trajectory
for all three predictions. The bench provides no evidence of improved
physical tracking.

Create the three forecast fixtures from the repository root and run the
comparison. Choose a fresh directory for each run.

```bash
mkdir -p results
run_dir=$(mktemp -d results/wind-reference-comparison-XXXXXXXX)
for case in nominal inaccurate calm; do
  case "$case" in
    nominal) wind='[0, 2]' ;;
    inaccurate) wind='[1, -1]' ;;
    calm) wind='[0, 0]' ;;
  esac
  printf '{"schema_version":1,"frame":"world_xy","units":"m/s","direction":"flow_to","velocity_xy_mps":%s,"issued_at_s":-10,"valid_from_s":-5,"valid_until_s":60,"uncertainty_mps":0.5,"source":"Synthetic constant-wind comparison (%s)"}\n' \
    "$wind" "$case" > "$run_dir/$case-forecast.json"
  .venv/bin/python scripts/compare_wind_references.py --jsbsim \
    --wind-forecast "$run_dir/$case-forecast.json" \
    --output "$run_dir/$case-cli.json"
done
```

In each backend's report, use `observed_position_neu_m` for the
physical trace and `held_commands` for the frozen inputs. Take the
norm of `final_observed_displacement_error_ne_m` in each reference to
recover the table values. The ignored `results/wind-reference-comparison/`
directory holds the three CLI reports alongside the original
`constant-wind.json` and `terminal-comparison.json`.

## Physical tracking of a straight transect

The offline JSBSim 1.3.3 bench ran two fresh C172P simulations per forecast
for 30 s at 0.01 s intervals. It kept the stock C172P airframe and wired the
bundled C172X heading and altitude autopilot into its pitch and roll control
sums in a temporary model copy. Both runs started at latitude and longitude
0°, at 100 m MSL and 44 m/s true airspeed, with a north heading and approximately
0.053° right bank. The model was trimmed in calm air, then initialized with
a constant eastward 2 m/s wind already present and about 2 m/s eastward
ground velocity. Both runs held trim throttle and a 100 m altitude setpoint.
The baseline held north heading. The forecast run held a fixed heading
offset computed from the forecast's east component and 44 m/s airspeed.
All three forecasts were valid through 60 s and used only their mean vectors.

Lateral deviation is east displacement from the same northbound ground
line through the initial position. The metrics include all 3001 samples.
The three independently executed baselines had identical traces.

| Run | Forecast (N, E), m/s | True heading setpoint | Maximum absolute deviation | RMS deviation | Sampled envelope |
|---|---:|---:|---:|---:|---|
| Common baseline | — | 0.000° | 58.33 m | 33.75 m | Fail |
| Nominal forecast | (0, 2) | 357.395° | 9.61 m | 7.98 m | Fail |
| Zero forecast | (0, 0) | 0.000° | 58.33 m | 33.75 m | Fail |
| Adverse forecast | (1, −1) | 1.302° | 84.28 m | 47.40 m | Fail |

The nominal forecast reduced the maximum deviation by 48.72 m. The
adverse forecast increased it by 25.94 m. Every run failed only the
vertical-acceleration check in the illustrative C172P profile. The maximum
absolute finite difference of vertical speed was 3.007 m/s² over the
interval ending at 0.02 s, against the 1.5 m/s² limit. All runs completed
and retained the engagement transient. These results cover a single
uniform wind and initial condition. The sampled envelope leaves excursions
between samples unresolved, and the bench evaluates lateral deviation
without an along-track timing requirement or an onboard wind estimate.

Recreate the three forecast JSON files using the fixture loop in the
preceding section, or reuse them from `results/wind-reference-comparison/`.
Use a fresh output directory for each repeat.

```bash
fixture_dir=results/wind-reference-comparison
run_dir=results/wind-tracking-comparison-repeat
for case in nominal calm inaccurate; do
  .venv/bin/python scripts/compare_wind_tracking.py \
    --wind-forecast "$fixture_dir/$case-forecast.json" \
    --output "$run_dir/$case-cli.json"
done
```

The ignored `results/wind-tracking-comparison/` directory holds the original
inputs and reports. The reports retain the model and profile hashes, actual
position traces, signed lateral deviation, and each sampled envelope check.

## Parallel civilian survey qualification

For export and replay of frozen references with a required wind matrix,
see the [parallel survey wind campaign](survey_wind_campaign.md).

The offline survey qualification runs two independent C172P simulations in
JSBSim. The aircraft start on the equator at 100 m MSL and 44 m/s true airspeed,
120 m apart, with parallel northbound survey lines. Each aircraft starts at the
heading computed from the designation forecast. The bundled altitude hold
filter sees its 100 m setpoint during trim with hold disabled, and the logged
run includes the altitude hold engagement. Fleet qualification requires both
aircraft to pass the sampled envelope, speed and 10 m lateral limits, and the
pair to meet a 60 m center-to-center interval separation bound.

Use the following commands from the repository root with JSBSim installed.
The nominal and mismatched forecasts cover the entire 30 s run in mission
time. Both cases use the same true eastward wind of 2 m/s. The stale
forecast expires while the survey would still be underway.

```bash
run_dir=results/survey-fleet-qualification
mkdir -p "$run_dir"
.venv/bin/python -c '
import json
from pathlib import Path
import sys

base = json.loads(Path("examples/scenarios/designation_wind_forecast.json").read_text())
for name, velocity, expiry in (
    ("nominal", [0.0, 2.0], 3600.0),
    ("mismatched", [1.0, -1.0], 3600.0),
    ("stale", [0.0, 2.0], 0.1),
):
    record = base | {"velocity_xy_mps": velocity, "valid_until_s": expiry}
    path = Path(sys.argv[1]) / (name + "-forecast.json")
    path.write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
' "$run_dir"
for case in nominal mismatched stale; do
  for repeat in 1 2; do
    status=0
    .venv/bin/python scripts/validate_survey_fleet.py \
      --wind-forecast "$run_dir/$case-forecast.json" \
      --output "$run_dir/$case-final-$repeat.json" || status=$?
    printf '%s %s exit=%s\n' "$case" "$repeat" "$status"
  done
  cmp "$run_dir/$case-final-1.json" "$run_dir/$case-final-2.json"
done
```

Two repeats per case under JSBSim 1.3.3 produced byte-identical JSON within
each case. The results directory is ignored by Git.

| Forecast (north, east), m/s | Peak lateral error by aircraft, m | Sampled envelope | Minimum sampled gap, m | Interval gap lower bound, m | Fleet result (exit) |
|---|---:|---|---:|---:|---|
| Nominal (0, 2) | 1.732, 1.732 | Both pass | 119.999998 | 119.249998 | Passed (0) |
| Mismatched (1, −1) | 88.816, 88.816 | Both pass | 119.999998 | 119.249998 | Failed (1) |
| Stale (0, 2) | — | — | — | — | Technical failure (2) |

Both aircraft exceeded the lateral limit with the mismatched forecast even
though they maintained spacing. The stale input failed before either aircraft
ran. Peak sampled ground speed was 43.954 m/s in the nominal case and
44.091 m/s in the mismatched case.

The 3,001 synchronized Earth-fixed samples give simultaneous center
distances. For each 0.01 s interval, the lower bound is the average endpoint
distance minus 0.75 m, floored at zero. This uses a continuous 75 m/s
Earth-fixed speed cap per aircraft. The sampled ground velocities and
Earth-fixed chord speeds check observed consistency with the cap. The
continuous cap remains an assumption. Tracking and envelope checks are
sampled. These results cover a short, obstacle-free survey in uniform wind,
with illustrative C172P limits and no body-volume, wake, sensor-error or
integration-error bound.
