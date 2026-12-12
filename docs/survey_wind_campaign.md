# Parallel survey wind campaign

The offline campaign evaluates civilian survey lines using frozen ground and
air-relative references. Forecast vectors are north/east in m/s and point
in the direction of flow. The designation forecast informs reference
generation. JSBSim receives the environmental wind separately for each replay.

## Export and replay

The export contains two northbound strips with separate geodetic origins
120 m apart at the equator. Each aircraft starts at 100 m MSL and 44 m/s
true airspeed. The point-mass reference uses the frozen (0, 2) m/s forecast
and propagates each strip over 30 s at 100 Hz. The shallow-bend variant uses
a smooth 1° bank pulse. The file contains both the local north/east/up
ground displacement and the air-relative states, together with the
designation forecast and illustrative point-mass profile. The replay
follows its own archived heading schedule with the bundled heading and
altitude holds, using a separately initialized C172P simulation for each
aircraft.

Run from the repository root with the project environment and JSBSim 1.3.3.

```bash
mkdir -p results
run_dir=$(mktemp -d results/survey-wind-run-XXXXXXXX)
forecast=examples/scenarios/survey_wind_forecast.json

.venv/bin/python scripts/generate_survey_reference.py \
  --wind-forecast "$forecast" --output "$run_dir/straight.json"
.venv/bin/python scripts/generate_survey_reference.py \
  --wind-forecast "$forecast" --output "$run_dir/straight-repeat.json"
cmp "$run_dir/straight.json" "$run_dir/straight-repeat.json"
.venv/bin/python scripts/generate_survey_reference.py \
  --wind-forecast "$forecast" --bend --output "$run_dir/bend.json"
.venv/bin/python scripts/generate_survey_reference.py \
  --wind-forecast "$forecast" --bend --output "$run_dir/bend-repeat.json"
cmp "$run_dir/bend.json" "$run_dir/bend-repeat.json"

.venv/bin/python scripts/replay_survey_reference.py \
  --plan "$run_dir/straight.json" --output "$run_dir/straight-nominal-replay.json"
.venv/bin/python scripts/replay_survey_reference.py \
  --plan "$run_dir/straight.json" --wind-north -2 \
  --output "$run_dir/straight-mismatch-replay.json"
```

The last command returns 1 and writes the rejected replay. Both exports were
byte-identical on repeat. The straight reference's file SHA-256 was
`76f0bd7733581f3748c310d5a62d024faebebdc795961035167c95eb22b0cd85`
and the bend reference's file SHA-256 was
`7b61a32b5e1664966fb4d1ad402cdc471d9e1935a16d373e30733a307d74b2f3`.
Each reference retained its file hash across all four winds. The two
straight replays used the same archived heading setpoints and the logged
throttle traces matched exactly. With an additional 2 m/s
headwind, both aircraft finished 59.9998 m farther south in JSBSim,
compared with the uniform-drift prediction of 60 m. In a separate export
comparison, changing only the forecast north component from 0 to −2 m/s
preserved the full air-state sequence and moved the predicted endpoints
60 m south.

## Required wind matrix

```bash
.venv/bin/python scripts/qualify_survey_references.py \
  --candidate "$run_dir/straight.json" --candidate "$run_dir/bend.json" \
  --output "$run_dir/qualification.json"
```

The campaign requires every case for a candidate to pass. It runs the
nominal (0, 2) m/s wind, a headwind discrepancy (−2, 2), a crosswind
discrepancy (0, 4) and a raised-cosine gust that adds up to 2 m/s east
from 10 to 15 s over the nominal wind. The output retains model and archive
identities, requested and observed wind, both aircraft traces and failure
reasons. This run returned 1 with `selection: null`. Use a fresh filename
when repeating qualification.

For the straight references, the audit projected each aircraft's
Earth-fixed trace into its own equatorial tangent frame. The timed error
is the 3D distance to the archived position at each clock tick. The lateral
error is east displacement from the reference north line, and the timing
estimate is the signed northward lag divided by reference groundspeed.
For the bend, lateral and timing errors are resolved on the local reference
tangent. The table shows fleet maxima for tracking and the minimum
clearance bounds. The obstacle is a synthetic sphere of radius 15 m,
centered 650 m north and midway between the initial survey origins.

| Reference | Wind case | Peak timed error, m | Peak lateral error, m | Peak local timing error, s | Pair bound, m | Obstacle bound, m | Outcome |
|---|---|---:|---:|---:|---:|---:|---|
| Straight | Nominal | 1.742 | 1.732 | 0.003 | 119.250 | 43.835 | Passed |
| Straight | Headwind discrepancy | 60.152 | 1.732 | 1.368 | 119.250 | 43.789 | Rejected |
| Straight | Crosswind discrepancy | 58.268 | 58.268 | 0.003 | 119.250 | 15.808 | Rejected |
| Straight | East gust | 4.639 | 3.946 | 0.064 | 119.250 | 44.597 | Passed |
| Shallow bend | Nominal | 13.876 | 13.796 | 0.033 | 119.250 | 43.850 | Rejected |
| Shallow bend | Headwind discrepancy | 62.233 | 10.307 | 1.393 | 119.250 | 43.501 | Rejected |
| Shallow bend | Crosswind discrepancy | 46.147 | 46.102 | 0.046 | 119.250 | 14.229 | Rejected |
| Shallow bend | East gust | 9.123 | 8.375 | 0.081 | 119.250 | 43.079 | Passed |

The straight headwind case failed timed position and local timing checks
with both aircraft still inside the lateral limit. The nominal bend failed
timed position and lateral checks. All eight replays passed their sampled
envelope checks and met the 60 m center-to-center pair and 10 m
center-to-obstacle-surface requirements. Both interval bounds use the two
endpoint distances and a continuous 75 m/s center speed cap per
aircraft. The sampled velocity and Earth-fixed chord checks evaluate
consistency with that cap. Model dynamics, tracking and timing evidence
are evaluated at the recorded samples. The ignored experiment directory
contains the raw replays, the qualification report and an independent
calculation from the raw Earth-fixed positions in `independent-audit.json`.

```bash
./scripts/test.sh tests/test_survey_wind_integration.py tests/test_survey_fleet.py
```

## Local wind requalification

Add `--local-wind` to run the same qualification matrix with the opt-in
heading correction. With no flag, replay follows the archived headings.
Both modes use the two frozen file hashes listed above and write every
case, including rejections. The commands below expect fresh output files.

```bash
out_dir=results/survey-wind-requalification
.venv/bin/python scripts/qualify_survey_references.py \
  --candidate "$run_dir/straight.json" --candidate "$run_dir/bend.json" \
  --output "$out_dir/local-wind-off.json"
.venv/bin/python scripts/qualify_survey_references.py --local-wind \
  --candidate "$run_dir/straight.json" --candidate "$run_dir/bend.json" \
  --output "$out_dir/local-wind-on.json"
```

Both runs returned 1 with `selection: null`. Each tracking result shows
the peak timed 3D error, peak absolute lateral error and peak equivalent
local timing error, in that order. Clearance is the minimum
center-to-obstacle-surface interval bound across both aircraft.

| Reference | Wind case | Off tracking (m / m / s) | On tracking (m / m / s) | Obstacle bound off / on (m) | Off outcome | On outcome |
|---|---|---:|---:|---:|---|---|
| Straight | Nominal | 1.742 / 1.732 / 0.003 | 2.408 / 2.407 / 0.006 | 43.835 / 42.251 | Passed | Passed |
| Straight | Headwind discrepancy | 60.152 / 1.732 / 1.368 | 60.253 / 3.266 / 1.369 | 43.789 / 41.559 | Rejected | Rejected |
| Straight | Crosswind discrepancy | 58.268 / 58.268 / 0.003 | 15.476 / 15.452 / 0.086 | 15.808 / 29.353 | Rejected | Rejected |
| Straight | East gust | 4.639 / 3.946 / 0.064 | 3.525 / 3.115 / 0.073 | 44.597 / 41.811 | Passed | Passed |
| Shallow bend | Nominal | 13.876 / 13.796 / 0.033 | 10.894 / 10.811 / 0.030 | 43.850 / 40.684 | Rejected | Rejected |
| Shallow bend | Headwind discrepancy | 62.233 / 10.307 / 1.393 | 61.455 / 6.449 / 1.387 | 43.501 / 39.682 | Rejected | Rejected |
| Shallow bend | Crosswind discrepancy | 46.147 / 46.102 / 0.046 | 13.837 / 13.832 / 0.066 | 14.229 / 27.785 | Rejected | Rejected |
| Shallow bend | East gust | 9.123 / 8.375 / 0.081 | 11.329 / 10.628 / 0.088 | 43.079 / 40.242 | Passed | Rejected |

All 16 completed replays passed sampled envelope checks and met the pair
and obstacle requirements. The pair interval lower bound rounded to
119.250 m in every case. The crosswind correction reduced lateral error
on both plans, and both remained above the 10 m threshold. The enabled
headwind cases still exceeded both the 10 m timed position limit and
the 1 s timing limit. Their diagnostic airspeed requests approached
46 m/s, while measured airspeed stayed near 44 m/s under held trim
throttle. The enabled shallow bend exceeded both 10 m position limits
during the gust and lost its only baseline pass.

The audit ties both modes to the pinned C172P fixture and checks the
control records against each aircraft's archived reference and measured
state at step start. Injected wind and its readback are retained for
observer verification. Missing or inconsistent control evidence is a
technical failure. The `local-wind-*-independent-audit.json` files in the
ignored rerun directory recalculate tracking and clearance from the
frozen plans and raw Earth-fixed traces. These results apply to two
30 s stock-model survey fixtures using ideal own-aircraft measurements.
Pair and obstacle bounds remain conditional on the continuous 75 m/s
center-speed cap. Envelope and tracking are sampled over the full clock.

## Legacy survey comparison

The original `validate_survey_fleet.py` command remains available. In JSBSim
1.3.3 it passed with forecast (0, 2) m/s and rejected forecast (1, −1) m/s
under the same actual (0, 2) m/s wind. Maximum absolute lateral errors were
1.732 m and 88.816 m respectively, with a 119.250 m interval separation
lower bound in both runs. See the [legacy survey procedure](jsbsim_wind_qualification.md#parallel-civilian-survey-qualification)
to reproduce these runs.

## Supplemental C172R sensitivity

The qualification report also contains a measured C172R single-flight
sweep using the existing conventional adapter and the pinned stock model
binding. This sweep starts in calm trim and ramps to the requested wind
over five seconds. Each case has 1,501 samples over 30 s.

| Wind case | Peak 3D tracking error, m | Peak lateral error, m |
|---|---:|---:|
| Nominal | 0.217 | 0.206 |
| Headwind discrepancy | 23.201 | 0.679 |
| Crosswind discrepancy | 1.524 | 0.331 |
| East gust | 0.712 | 0.259 |

The C172R results are descriptive measurements for a single straight
line and a different controller. The campaign's fleet selection uses
the C172P replay matrix.

## Separate Skywalker X8 model experiment

The survey replay uses the C172P fixture. The existing wind-only JSBSim
adapter also replayed a previously archived Skywalker X8 reference in a
separate experiment. This experiment uses its own model binding, flight
path and acceptance checks. See the [X8 model and asset provenance](jsbsim_maneuvers.md#skywalker-x8).

With the existing X8 fixture at `results/jsbsim-replay/x8-rejeu-3d/`,
repeat the sweep into a fresh output directory.

```bash
.venv/bin/python scripts/validate_jsbsim_x8_campaign.py --wind-only \
  --mission results/jsbsim-replay/x8-rejeu-3d/mission.json \
  --bindings results/jsbsim-replay/x8-rejeu-3d/bindings.json \
  --output results/survey-wind-integration/second-model-x8
```

All 15 cases completed under JSBSim 1.3.3. Eleven passed and four were
rejected. The archived mission SHA-256 was
`dc89506b6c64569d2883f76728114e96127142d169f0a20b41d3b5e21aea0b0a`
in every report, and the 15 archived mission copies were byte-identical.
The peak tracking errors below come from the Euclidean distance between
the measured and reference positions in the 6,251 samples in each trace.

| Wind case | Peak 3D tracking error, m | Replay outcome |
|---|---:|---|
| Calm | 2.19 | Passed |
| Tailwind, 3 m/s | 23.26 | Rejected |
| Headwind, 3 m/s | 23.41 | Rejected |
| Tailwind, 5 m/s | 147.81 | Rejected |
| Headwind, 5 m/s | 152.80 | Rejected |

The other passing cases were both 1 m/s longitudinal winds, all six
crosswinds and both deterministic lateral gusts. The summary and traces
are in `results/survey-wind-integration/second-model-x8/`. The X8
experiment evaluates individual replay through the existing adapter.
