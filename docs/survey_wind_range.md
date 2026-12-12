# Offline straight-survey wind sweep

This experiment uses a frozen 30 s civilian survey reference with a northward
track, 100 m MSL initial altitude, 44 m/s initial true airspeed, and a
forecast of 0 m/s north and 2 m/s east. The clock has 3,001 samples at
100 Hz. Each replay initializes two independent stock C172P simulations
120 m apart so the existing pair-separation gate can be evaluated. A
single-leg replay can measure tracking and envelope but cannot evaluate that
gate. JSBSim 1.3.3 supplies the plant dynamics.

The predeclared matrix includes the nominal wind and five discrepancy
magnitudes in each of four directions. The magnitudes are 0.25, 0.5, 1,
1.5 and 2 m/s. Headwind subtracts from the north component, tailwind adds
to north, and less/more eastward flow subtracts from/adds to east. In each
sample the other component stays at its forecast value. The simulator
holds the resulting wind constant for the full replay.

Both modes use the same archived bytes and the same geometry, clock,
initialization and qualification gates. Baseline follows the archived
headings. Local wind estimates horizontal flow from each aircraft's own
measurements and uses it to update the heading request for the archived
ground velocity. Requested airspeed is a diagnostic. Both modes hold
trim throttle.

## Reproduce

```bash
mkdir -p results/survey-wind-range
.venv/bin/python scripts/generate_survey_reference.py \
  --wind-forecast examples/scenarios/survey_wind_forecast.json \
  --output results/survey-wind-range/straight.json
.venv/bin/python scripts/measure_survey_wind_range.py \
  --plan results/survey-wind-range/straight.json \
  --output results/survey-wind-range/repeat
./scripts/test.sh tests/test_measure_survey_wind_range.py
```

Use a new output directory for each invocation. The script defaults to
both modes and also accepts `--mode baseline` or `--mode local-wind`.
The output contains `summary.json` and compressed full replay evidence for
each returned case. The summary records the file and reference hashes,
the signed wind matrix, failed gates, flight and control diagnostics, and
missing cases. An exit status of 0 means all requested samples were
measured and audited, including physical rejections. Exit status 2
indicates missing or unauditable evidence or an input/output error.

The audit uses the existing initial-position, 10 m timed 3D position,
10 m lateral, 1 s local timing, sampled envelope, and ground-speed
checks. It also checks archived identity, injected-wind readback, 60 m
pair separation and 10 m center-to-obstacle-surface clearance. The
interval clearance bounds assume a continuous 75 m/s center speed cap,
with measured velocities and Earth-fixed chords checked for consistency.
See the [survey qualification campaign](survey_wind_campaign.md) for the
model and obstacle fixture.

The directional summary reports the smallest sampled magnitude rejected
by a physical gate and lists unavailable samples separately. Passing
samples and first measured rejections describe only the tested winds,
airframe, controller, reference and 30 s duration.

## Measured samples

The file SHA-256 was
`76f0bd7733581f3748c310d5a62d024faebebdc795961035167c95eb22b0cd85`.
Both modes passed at nominal wind. The table gives the magnitude of
each passing discrepancy and the first measured rejection in m/s.

| Direction | Baseline passing | Baseline first rejection | Local-wind passing | Local-wind first rejection |
|---|---|---:|---|---:|
| Headwind | 0.25 | 0.5 | 0.25 | 0.5 |
| Tailwind | 0.25 | 0.5 | 0.25 | 0.5 |
| Less eastward | 0.25 | 0.5 | 0.25, 0.5, 1, 1.5 | 2 |
| More eastward | 0.25 | 0.5 | 0.25, 0.5, 1 | 1.5 |

**Along-track and timing.** Headwind produced a lag and tailwind an
advance. At 0.5 m/s, timed position error peaked between 14.72 and
15.35 m across both signs and modes. Peak lateral error remained below
2.56 m and peak local timing error below 0.35 s, so timed 3D position
was the first gate to reject those samples. At 1.5 and 2 m/s both signs
also exceeded the 1 s local timing limit. The local wind mode issued
heading corrections while trim throttle remained fixed, so it left
longitudinal drift of similar size.

**Cross-track.** The first rejections in both eastward directions
exceeded the lateral and timed 3D limits. With local wind enabled, the
2 m/s less-eastward and 1.5 m/s more-eastward discrepancies reached
10.69 and 12.18 m peak lateral error respectively. Their peak equivalent
timing errors were 0.014 and 0.061 s. The heading adjustments reduced
lateral drift, with distinct measured outcomes on the two sides of the
nominal flow.

All 42 samples returned auditable evidence. The frozen input, summary
and full replays are archived under `results/survey-wind-range/`, with
the measured comparison in `final/`.
