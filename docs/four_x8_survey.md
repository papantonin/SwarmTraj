# Offline four-X8 timed survey qualification

This JSBSim qualification flies four Skywalker X8 models along parallel
civilian survey strips. Each simulated aircraft tracks its own timed
trajectory using its own observed state and elapsed clock. The offline
observer compares the resulting traces on the shared elapsed-time grid.
Running the four instances sequentially provides repeatable simulated
timestamps and leaves wall-clock coordination unassessed.

The survey lasts 30 s at 50 Hz. The four level references start northbound
at 120 m altitude with east offsets of 0, 120, 240 and 360 m. The
controller's nominal reference speed is 20 m/s. Each measured start is
about 5 m east of its own reference. Each payload identifies one aircraft
and has its own trajectory digest. The east wind and headwind ramp from
calm over 5 s to 2 m/s. The bench uses the same controller settings in
all four cases, including disabled wind compensation.

Each aircraft has its own virtual survey gate centered at its 25 s
reference position and perpendicular to the incoming reference segment.
The observer interpolates the first forward crossing and requires it to
fall within 24–26 s and 10 m of the center. Full-trace tracking requires
at most 10 m of time-aligned 3D error, 10 m of lateral error, and 1 m of
lateral error from 25 through 30 s. Each trace also undergoes the
single-aircraft sampled flight-envelope and wind read-back checks.

## Measured results

In JSBSim 1.3.3 all 16 aircraft runs passed the gate, wind read-back and
sampled envelope checks. All six aircraft pairs and all four
aircraft-to-obstacle checks passed in each case. The four headwind runs
exceeded the 10 m timed-position limit, so the headwind fleet failed.

| Shape | Wind | Latest gate (s) | Largest gate miss (m) | Peak timed error (m) | Fleet |
| --- | --- | ---: | ---: | ---: | --- |
| Straight | Calm | 25.0001 | 0.0038 | 5.0069 | Pass |
| Straight | East | 25.0394 | 0.0590 | 5.0069 | Pass |
| Straight | Headwind | 25.7618 | 1.0017 | 15.3159 | Fail |
| Gentle bend | Calm | 25.0016 | 0.0580 | 5.0069 | Pass |

Pair distances are between aircraft centers and require at least 60 m.
Obstacle clearance is measured from each aircraft center to the surface
of a virtual 15 m sphere and requires at least 10 m. The sphere is
centered at north 300 m, east 60 m and up 0 m in the tangent frame at
0° N, 0° E and 120 m altitude. Both checks use measured Earth-centered,
Earth-fixed (ECEF) coordinates, with the obstacle center transformed
into that frame.

| Shape | Wind | Closest pair | Sample minimum (m) | Sample time (s) | Pair lower bound (m) | Worst interval (s) | Lowest obstacle bound (m) |
| --- | --- | --- | ---: | ---: | ---: | --- | ---: |
| Straight | Calm | 1, 2 | 119.99976 | 8.00 | 118.49976 | 7.98–8.00 | 44.19542 |
| Straight | East | 1, 2 | 119.99977 | 8.04 | 118.49977 | 8.04–8.06 | 44.20879 |
| Straight | Headwind | 1, 2 | 119.99983 | 8.28 | 118.49983 | 8.28–8.30 | 44.22013 |
| Gentle bend | Calm | 1, 2 | 119.99976 | 8.00 | 118.49976 | 7.98–8.00 | 36.54354 |

Aircraft 1 had the lowest obstacle bound in each case. Each interval
bound uses the mean of endpoint distances minus half the interval
duration times the relative speed cap. The assumed continuous speed cap
is 75 m/s per aircraft, which gives 150 m/s for an aircraft pair and
75 m/s for an aircraft versus the static sphere. The observer checks
measured ground velocities and ECEF chord speeds against that cap.
These sampled checks leave the continuous cap conditional. The evidence
covers aircraft centers, one geometric obstacle and the recorded 30 s
window. It leaves swept airframe geometry, response to obstacles, clock
skew, concurrent execution, live traffic and real flight unassessed.

## Reproduce

Prepare the [pinned X8 model cache](jsbsim_maneuvers.md#skywalker-x8)
and use a fresh output directory for each case. The headwind case is a
negative tracking trial and returns status 1. The other three cases
return status 0. Reusing an output directory returns status 2.

```bash
campaign=results/four-x8-survey/reproduction
for wind in calm steady_east headwind; do
  .venv/bin/python scripts/qualify_four_x8_survey.py \
    --output-dir "$campaign/straight-$wind" --wind-case "$wind" --shape straight
done
.venv/bin/python scripts/qualify_four_x8_survey.py \
  --output-dir "$campaign/gentle_bend-calm" --wind-case calm --shape gentle_bend

FOUR_X8_SURVEY_EVIDENCE="$campaign" \
  ./scripts/test.sh tests/test_four_x8_survey_integration.py
```

The measured evidence is under
`results/four-x8-survey/verified-sNwydw/`. Each case contains
`summary.json`, `limits.json` and `evidence/x8-{1,2,3,4}.json`.
Each aircraft file carries its own trajectory, controller and model
identity, sampled elapsed clock, ECEF positions, and gate and envelope
results. The regression checks recompute distances and interval bounds,
including the worst pair and interval, and reject missing ECEF samples,
truncated traces and disagreeing clocks. The earlier run under
`results/four-x8-survey/qa-mVwA20/` is retained as interim evidence from
the observer that used local coordinates.

## Opt-in wind compensation comparison

Add `--wind-compensation` to enable the local controller setting for each of
the four independent replays. With the flag omitted, compensation stays off.
Both modes use the same four timed references and the fixed gates above. The
matched campaign reran both reference shapes in calm, steady east, headwind,
and lateral gust conditions. The gust is a 2 m/s eastward pulse from 10 to
15 s. The comparison checked matching trajectory digests, model assets,
profiles, trim, wind schedules, and controller settings other than the switch.

| Shape | Wind | Fleet off | Fleet on | Peak timed error off → on (m) |
| --- | --- | --- | --- | ---: |
| Straight | Calm | Pass | Pass | 5.007 → 5.007 |
| Straight | Steady east | Pass | Pass | 5.007 → 5.007 |
| Straight | Headwind | Fail | Pass | 15.316 → 5.007 |
| Straight | Lateral gust | Pass | Pass | 5.007 → 5.007 |
| Gentle bend | Calm | Pass | Pass | 5.007 → 5.007 |
| Gentle bend | Steady east | Pass | Pass | 5.007 → 5.007 |
| Gentle bend | Headwind | Fail | Pass | 15.252 → 5.007 |
| Gentle bend | Lateral gust | Pass | Pass | 5.007 → 5.007 |

All six pair gates and four obstacle gates passed in each of the 16 runs.
The only gate failures were the four timed-position checks in each
uncompensated headwind case. Some passing metrics worsened with compensation.
The straight gust's final-interval lateral error rose from 0.009 to 0.084 m
and its lowest obstacle bound fell from 44.208 to 43.150 m. The bend gust's
lowest obstacle bound fell from 36.620 to 35.775 m. Both headwind gate
misses grew by roughly 0.07 m while the crossings moved closer to 25 s.

The retained raw traces, limits, CLI logs and summaries are in
`results/four-x8-survey/wind-compensation-requalification.tar.gz`. Extract
the archive under `results/four-x8-survey/` and point the independent test
at the extracted directory.

```bash
FOUR_X8_COMPENSATION_EVIDENCE=results/four-x8-survey/wind-compensation-requalification \
  ./scripts/test.sh tests/test_four_x8_survey_integration.py -k compensation_campaign
```
