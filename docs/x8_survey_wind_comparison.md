# X8 civil survey wind comparison

In JSBSim 1.3.3, enabling onboard horizontal wind compensation reduced
the worst timed position error on the straight, 2 m/s headwind survey
from **15.32 m to 5.01 m** across four aircraft. The gentle-bend
headwind case also moved from failing to passing. The enabled mode
increased the straight-headwind gate miss from about 1.00 m to 1.08 m
as the vertical offset increased. Both misses were within the 10 m
gate radius.

## Straight headwind from measured samples

The 20 m/s reference runs north at 120 m altitude. Each aircraft starts
about 5 m east of its strip centerline. The observer finds the first
forward crossing of the plane through the 25 s reference point by
linear interpolation of the measured positions and clock. The gate
miss is the spatial distance to the gate center. The timed error
compares the position against the reference at the actual elapsed time.
On this route, the timed along-track error at the gate equals
`-20 * (crossing time - 25)` metres. East and up errors are signed.

The table uses aircraft 1, which reproduced the historical 15.3159 m
disabled peak and matched the corresponding single-aircraft replay.
The enabled four-aircraft maximum of 5.0069 m occurs at the start on the
strip with the largest measured initial offset. Aircraft 1 peaks at
5.0001 m during its initial offset recovery.

| Mode and event | Elapsed (s) | Along (m) | East (m) | Up (m) | Timed norm (m) | Airspeed (m/s) | North ground speed (m/s) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Off, sampled peak | 23.3000 | -15.2853 | -0.0036 | +0.9674 | 15.3159 | 22.0010 | 20.0010 |
| Off, first crossing | 25.7618 | -15.2350 | -0.0019 | +1.0017 | 15.2679 | 22.0356 | 20.0356 |
| On, sampled peak | 0.0400 | ~0 | +5.0001 | ~0 | 5.0001 | 20.0003 | 20.0000 |
| On, first crossing | 25.0532 | -1.0640 | -0.0074 | +1.0777 | 1.5144 | 22.1207 | 20.1207 |

At the disabled peak and crossing the north ground speed had recovered
to about 20 m/s. At 10 s, the disabled aircraft was still moving north
at 18.89 m/s and had accumulated 10.15 m of along-track lag. The enabled
aircraft was moving north at 20.02 m/s with 3.64 m of lag at that point.
The off-mode requested airspeed and applied setpoint
were 22.140 m/s in the step preceding the peak and 22.133 m/s in the step
containing the crossing. The corresponding normalized controller throttle
commands were 0.2598 and 0.2586, and the observed elevator deflections
were 4.50° and 4.51°. The absolute bank was below 0.006° at both points.
Through the scheduled gate at 25 s, the maximum requested airspeed was
22.140 m/s against a 24 m/s profile maximum, and the maximum throttle
command was 0.2646 against a limit of 1. No airspeed setpoint or throttle
clipping was observed. These samples support lag from the speed response
to the headwind and subsequent along-track correction.

At the enabled crossing, the controller's horizontal wind estimate was
approximately −2 m/s north and 0 m/s east. The held airspeed setpoint was
22.149 m/s and normalized throttle was 0.2563. The elevator deflection
was 4.55° and the bank was 0.003°. Through the scheduled gate, the
maximum airspeed request was 22.495 m/s and the maximum normalized
throttle was 0.2824, with no clipping. The 3D gate miss remained largely
vertical in both modes. The observer records the scaled JSBSim throttle
property separately from the controller's normalized command. The audit
interpolates measured speed and deflection at the crossing and reads
the held command directly from the step containing that time.

## Paired four-aircraft evidence

Each of the 16 CLI runs recorded four independent 30 s aircraft traces
at 50 Hz. The same case in both modes used identical own-aircraft timed
reference payloads and recomputed SHA-256 digests, initial samples, trim,
model assets, profile and controller settings apart from the switch.
The observer verified the commanded and read-back wind components at
each tick. The strips are 120 m apart. Steady wind ramps from calm to
2 m/s in 5 s. The eastward gust peaks at 2 m/s over the 10–15 s pulse.

All three previously published positives persisted (straight calm,
straight steady east and gentle-bend calm). The additional straight
lateral gust, gentle-bend steady east and gentle-bend lateral gust cases
passed in both modes. With compensation off, each of the four aircraft
failed the 10 m timed-position limit in each headwind case. With
compensation on, all eight cases passed. All 64 traces passed the gate,
wind read-back and sampled envelope checks. The other tracking limits
were 10 m lateral and 1 m lateral during the final 5 s.

| Route | Wind | Peak timed error off → on (m) | Latest gate off → on (s) | Worst pair bound off → on (m) | Worst obstacle bound off → on (m) |
| --- | --- | ---: | ---: | ---: | ---: |
| Straight | Calm | 5.007 → 5.007 | 25.0001 → 25.0001 | 118.4998 → 118.4998 | 44.195 → 44.195 |
| Straight | Steady east | 5.007 → 5.007 | 25.0394 → 25.0033 | 118.4998 → 118.4998 | 44.209 → 44.186 |
| Straight | Headwind | 15.316 → 5.007 | 25.7618 → 25.0532 | 118.4998 → 118.4997 | 44.220 → 44.186 |
| Straight | Lateral gust | 5.007 → 5.007 | 25.0019 → 24.9988 | 118.4998 → 118.4998 | 44.208 → 43.150 |
| Gentle bend | Calm | 5.007 → 5.007 | 25.0016 → 25.0016 | 118.4998 → 118.4998 | 36.544 → 36.544 |
| Gentle bend | Steady east | 5.007 → 5.007 | 25.0218 → 25.0127 | 118.4998 → 118.4998 | 36.550 → 36.683 |
| Gentle bend | Headwind | 15.252 → 5.007 | 25.7598 → 25.0542 | 118.4998 → 118.4997 | 35.859 → 36.363 |
| Gentle bend | Lateral gust | 5.007 → 5.007 | 24.9996 → 25.0028 | 118.4998 → 118.4998 | 36.620 → 35.775 |

The audit recomputed all six center-to-center pair distances and four
aircraft-center to sphere-surface distances per trial from synchronized
ECEF samples. Each interval lower bound uses the two endpoint distances
and an assumed continuous speed cap of 75 m/s per aircraft. Measured
ground speeds and ECEF chord speeds remained below the cap. The pair
minimum was approximately 120 m sampled and 118.50 m bounded, above
the 60 m requirement. The lowest obstacle bound was 35.775 m in the
enabled gentle-bend gust, above the 10 m requirement. In the straight
gust case the enabled bound fell by 1.058 m. The worst gate miss also
increased in both headwind cases and in the straight steady-east and
straight gust cases. The final-interval lateral error in the straight
gust increased from 0.009 m to 0.084 m against a 1 m limit. These
changes remained within their applicable thresholds. These are conditional center-distance bounds for one
virtual sphere and the recorded window.

## Altitude coverage

Every matrix reference is level and all applied winds vary only with
elapsed time. Measured vertical motion reflects departures from that
level reference. The campaign leaves commanded X8 altitude changes,
wind varying with height and their interaction unassessed.

As a separate check, the existing isolated stock C172P descent-recovery
fixture in still air settled at 5.46 s, with 9.179 m of observed altitude
loss and peak lift-to-weight of 1.053. It uses its own simulated trim
transition. A civil X8 timed survey fixture that combines a scheduled
altitude transition with an explicit height-dependent wind field remains
a gap for the next iteration.

The flight experiments use independently simulated aircraft, the pinned
X8 model and a single observer. They leave concurrent execution, real
flight, airframe swept geometry and active obstacle avoidance unassessed.
See the [four-X8 survey bench](four_x8_survey.md) and the
[pinned model setup](jsbsim_maneuvers.md#skywalker-x8).

## Reproduce

Use fresh output directories with the pinned local X8 model cache. The
single-aircraft diagnostic retains calm and straight-headwind runs in
both modes and returns 1 because it retains the disabled headwind
failure. Fleet runs return 0 on a pass and 1 on a qualification failure.
The two off-mode fleet headwind failures are expected.

```bash
single=results/x8-survey-headwind-ab-reproduction
matrix=results/four-x8-survey/wind-compensation-reproduction
audit=results/x8-survey-wind-audit
mkdir -p "$audit"

status=0
.venv/bin/python scripts/diagnose_x8_survey_headwind.py --output-dir "$single" || status=$?
if [[ "$status" != 1 ]]; then exit 1; fi
for mode in off on; do
  mode_flag=()
  if [[ "$mode" == on ]]; then mode_flag=(--wind-compensation); fi
  for shape in straight gentle_bend; do
    for wind in calm steady_east headwind lateral_gust; do
      status=0
      .venv/bin/python scripts/qualify_four_x8_survey.py \
        --output-dir "$matrix/$mode/$shape-$wind" \
        --shape "$shape" --wind-case "$wind" "${mode_flag[@]}" || status=$?
      expected=0
      if [[ "$mode" == off && "$wind" == headwind ]]; then expected=1; fi
      if [[ "$status" != "$expected" ]]; then exit 1; fi
    done
  done
done

X8_WIND_BASELINE="$matrix/off/straight-headwind" X8_WIND_MATRIX="$matrix" \
  X8_WIND_SINGLE="$single" X8_WIND_AUDIT_DIR="$audit" \
  ./scripts/test.sh tests/test_x8_wind_comparison.py

.venv/bin/python scripts/validate_jsbsim_maneuvers.py --cases descent_recovery \
  --output "$audit/c172p-descent-recovery-reproduction.json"
```

For the recorded audit, set `X8_WIND_MATRIX` to
`results/four-x8-survey/wind-compensation-requalification.tar.gz`,
`X8_WIND_BASELINE` to `results/four-x8-survey/verified-sNwydw/straight-headwind`
and `X8_WIND_SINGLE` to `results/x8-survey-headwind-ab-final`. The audit
reads individual traces directly from the matrix archive and writes its
derived results to the ignored audit directory. A separate fresh enabled
straight-headwind fleet run also passed.
