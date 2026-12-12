# Nominal shallow survey bend

Aircraft 1 in the archived JSBSim 1.3.3 C172P simulation fell behind the
scheduled right turn and accumulated 13.796 m of left-of-track error.
The measured wind agreed with the forecast. The recorded aileron
deflection followed its command on the same sample, while measured bank
peaked 5.07 s after reference bank. Changing only the stock heading-to-roll
filter coefficient in a separate single-aircraft replay reduced the miss
by about 1 m, with both 10 m position gates still exceeded.

## Frozen evidence

Run from the repository root with the project environment.

```bash
d=results/survey-wind-integration
sha256sum "$d/bend.json" "$d/bend-nominal-replay.json"
out=$(mktemp -d)
.venv/bin/python scripts/diagnose_survey_bend.py \
  --plan "$d/bend.json" --replay "$d/bend-nominal-replay.json" \
  --aircraft-id 1 --output "$out/bend-diagnosis.json"
./scripts/test.sh tests/test_diagnose_survey_bend.py tests/test_replay_survey_reference.py
```

The plan file SHA-256 is
`7b61a32b5e1664966fb4d1ad402cdc471d9e1935a16d373e30733a307d74b2f3`.
The replay file SHA-256 is
`db74833e39f944e1d5d945706f05d3e97b65ed00fabea7e492731a4c07f1f080`.
The diagnostic succeeded and emitted 3,001 matched samples. It verifies
the replay's recorded plan hash, matches samples on the mission clock,
and recomputes errors from ECEF positions projected into the frozen
origin's north/east/up frame. Signed lateral error is positive to
the right of the local ground tangent. The underlying replay was rejected.
The two focused test modules passed all 11 tests.

## Signal timing

Headings and tracks are clockwise from true north. The replay converts
archive radians to degrees in [0, 360) and holds each heading for the
following 10 ms step. The comparison pairs the measured step-end heading
with the heading held during that step and wraps their difference into
[−180°, 180°). The table shows the scheduled heading at the row's clock.
Positive bank corresponds to a right turn. Reference bank is the
point-mass bank pulse. The JSBSim adapter supplies a heading setpoint
and the bundled autopilot derives its own roll demand.

| Time, s | Scheduled heading, ° | Actual heading, ° | Reference bank, ° | Actual bank, ° | Reference ground track, ° | Actual ground track, ° | Lateral error, m |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 0 | −2.605 | −2.605 | 0.000 | 0.053 | 0.000 | −0.002 | 0.000 |
| 5 | −2.509 | −2.671 | 0.250 | 0.047 | 0.096 | −0.064 | −0.240 |
| 10 | −1.951 | −2.561 | 0.750 | 0.352 | 0.654 | 0.058 | −1.612 |
| 15 | −0.933 | −2.006 | 1.000 | 0.822 | 1.671 | 0.618 | −4.845 |
| 20 | 0.085 | −1.006 | 0.750 | 1.066 | 2.688 | 1.609 | −9.105 |
| 25 | 0.643 | 0.025 | 0.250 | 0.829 | 3.244 | 2.623 | −12.461 |
| 30 | 0.739 | 0.633 | 0.000 | 0.348 | 3.340 | 3.224 | −13.796 |

The onset sample is the first of consecutive above-threshold samples
spanning at least 0.5 s. Absolute bank error first sustained more
than 0.25° at **5.82 s**, heading error more than 0.25° at **6.26 s**,
and lateral error more than 2 m at **10.80 s**. These diagnostic
thresholds mark the divergence and leave the acceptance gates unchanged.
The timed 3D error first exceeded 10 m at **21.06 s** and absolute
lateral error at **21.12 s**, using the first exceeding sample without
a dwell. At 30 s the timed error was 13.876 m. Peak equivalent local
timing error was 0.0335 s.

## Wind, wrap and aileron response

- The flow-to forecast of (0, 2) m/s north/east gives an initial air heading
  of `asin(-2 / 44)`, or −2.605°, and a northbound ground track. Subtracting
  the measured wind from measured ground velocity gives −2.607° initial
  air track and −0.002° ground track. The largest north/east wind component
  difference from forecast was under 6e−14 m/s. Integrating measured
  minus reconstructed reference east ground velocity reproduces the ECEF
  east miss within 1.6 µm in this trace, tying the displacement to the
  accumulated ground-velocity difference.
- The scheduled heading crosses north between 19.50 and 19.51 s.
  The measured heading crosses between 24.85 and 24.86 s. The largest
  wrapped measured-minus-held heading error was −1.154° at 17.67 s,
  before either crossing. In the instrumented repeat, the raw autopilot
  subtraction at 20 s was −358.937°. The stock wrap adds 360°, yielding
  about +1.063° of heading demand before its lag. The signed heading,
  ground track and lateral displacement therefore agree with an
  under-turn in this part of the trace.
- The stock C172P XML scales its clipped roll input to aileron position
  directly. After the first 2 s, the logged left aileron and autopilot
  command have a same-sample correlation of 1.000000, greater than the
  correlations at shifts of ±1 and ±2 samples. The initial engagement
  had a distinct transient, including −17.77° left aileron at 0.01 s.
  These data provide no evidence of a multi-second surface actuator
  delay. The bank pulse comparison includes outer-loop filtering,
  feedback, and airframe response. Its 5.07 s peak separation is a
  descriptive timing difference rather than an identified time constant.

The pinned `c172ap.xml` uses the approximate `57.3` radians-to-degrees
gain, introducing about +0.026° near 357°. At engagement the instrumented
stock heading error is −0.0263° despite agreement of the archived heading
and measured yaw at trim. This conversion bias is a concrete fixture
issue. Its contribution to the final miss was not isolated. The measured
multi-second under-turn and later over-bank do not require a reversed
axis or a north-wrap discontinuity to explain their direction.

## Isolated filter comparison

The following command repeats one aircraft with constant nominal wind and
the same frozen commands, stock model, initialization, clock and tracking
limits. It sets the existing JSBSim `ap/hdg-roll-err-c1` property at
initialization and observes the stock internal lag output. It writes
neither input archive.

```bash
PYTHONPATH=scripts .venv/bin/python - <<'PY'
import json
from pathlib import Path

import numpy as np
import jsbsim_survey_flight as sim
from replay_survey_reference import _local_frame, _tracking_metrics

directory = Path("results/survey-wind-integration")
aircraft = json.loads((directory / "bend.json").read_bytes())["aircraft"][0]
archived = json.loads((directory / "bend-nominal-replay.json").read_bytes())
time = np.array(aircraft["time_s"])
heading = np.rad2deg(np.array(aircraft["air_reference"])[:, 1]) % 360
wind = np.tile([0., 2., 0.], (len(time) - 1, 1))
origin = aircraft["origin"]
initialize, observe = sim.initialize, sim.observe

for coefficient in (.5, 2.):
    def instrument_initialize(*args, **kwargs):
        fdm = initialize(*args, **kwargs)
        fdm["ap/hdg-roll-err-c1"] = coefficient
        return fdm

    def instrument_observe(fdm, start):
        return observe(fdm, start) | {
            key: fdm[key] for key in (
                "ap/hdg-roll-err-c1", "fcs/heading-roll-error-lag",
                "fcs/heading-error", "fcs/heading-true-degrees",
            )
        }

    sim.initialize, sim.observe = instrument_initialize, instrument_observe
    flight = sim.run_survey_reference(
        heading, origin["latitude_deg"], origin["longitude_deg"], origin["altitude_m"],
        aircraft["initial_state"]["airspeed_m_s"], time, wind,
    )
    trace = flight["trace"]
    offset, basis = _local_frame(origin)
    measured = (trace["earth_fixed_position_xyz_m"] - offset) @ basis.T
    metrics = _tracking_metrics(time, np.array(aircraft["position_neu_m"]), measured)
    if coefficient == .5:
        assert np.array_equal(trace["heading_deg"], archived["aircraft"][0]["trace"]["heading_deg"])
    print(coefficient, set(trace["ap/hdg-roll-err-c1"]), time[np.argmax(trace["bank_deg"])],
          metrics["max_abs_lateral_error_m"], metrics["max_timed_position_error_m"],
          metrics["checks"], flight["sampled_envelope_checks"])
PY
```

| Filter coefficient | Measured bank peak time, s | Peak lateral error, m | Peak timed error, m |
|---:|---:|---:|---:|
| 0.5, stock | 20.07 | 13.796 | 13.876 |
| 2.0, comparison | 18.95 | 12.810 | 12.884 |

The stock repeat matched the archived heading samples exactly and reproduced
both position maxima. Both settings passed the sampled envelope and
initial-position and local-timing checks. The faster filter moved the
bank peak earlier and reduced the measured miss in this comparison.
This single intervention establishes sensitivity to the stock filter
setting for this fixture. It leaves the relative contributions of the
rest of the heading loop, trim, and airframe dynamics unresolved.
