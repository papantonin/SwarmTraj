# Offline timed-position qualification for a civil survey

The [four-X8 timed survey qualification](four_x8_survey.md) extends the
offline bench to independent parallel strips with pair and obstacle checks.

Each JSBSim run flies one aircraft over a virtual survey route. The
qualification covers C172P and Skywalker X8 on straight and gently bending
references, with calm conditions, a steady east wind, a steady headwind or a
lateral gust. The virtual survey gate is the reference position at 25 s.
The observer locates the first forward crossing of the plane through that
point with normal along the incoming reference segment. It interpolates
between bracketing measured samples and requires the crossing to be within
24–26 s and 10 m of the gate center. It retains all 1,501 measured samples
from 0 through 30 s at 50 Hz.

Both reference shapes fly level at 120 m and start northbound. Nominal
ground speed is 44 m/s for C172P and 20 m/s for X8. Each measured initial
position is 5 m east of the reference within 0.1 m. The bend runs from 8 to
22 s and peaks at 8° east of north. For each model and shape, the calm run
and disturbed runs use identical reference coordinates and timestamps,
model assets, profile and controller settings. The replay records the
controller reference evaluated at each elapsed sample. Both controllers
used the bench's wind-compensation setting of `false` throughout.

The observer records wind in north, east, down order in metres per second.
Each steady case starts calm and ramps over 5 s with a half cosine to
`(0, 2, 0)` for the east wind or `(-2, 0, 0)` for the headwind. The
lateral gust is eastward between 10 s and 15 s, with magnitude
`(1 - cos(2π(t - 10)/5)) m/s` and a 2 m/s peak at 12.5 s. Wind is zero
outside the gust interval. The read-back comparison uses an absolute
tolerance of 0.000001 m/s per component against the command associated with
the same physical sample. At 0 s the bench is trimmed in calm air. For each
later sample it applies the wind command before the step ending at that
timestamp and reads back the wind after the step. The greatest absolute
command/read-back component difference over the matrix was below
`6.1e-14 m/s`, including the gust peak.

## Measured results

All 16 cases passed the gate and sampled physical-envelope checks. Nine
passed the complete qualification. Tracking additionally requires at most
10 m of time-aligned 3D position error and 10 m of lateral error over the
full trace, and at most 1 m lateral error from 25 through 30 s. Lateral
error is projected perpendicular to the local horizontal reference segment.

| Model | Shape | Wind | Gate offset (s) | Gate miss (m) | Peak timed error (m) | Final 5 s peak lateral (m) | Overall |
| --- | --- | --- | ---: | ---: | ---: | ---: | --- |
| C172P | Straight | Calm | −0.0003 | 0.4612 | 5.0001 | 0.6542 | Pass |
| C172P | Straight | East | +0.0124 | 0.4197 | 5.0001 | 0.6627 | Pass |
| C172P | Straight | Headwind | +0.5210 | 1.0667 | 23.5276 | 0.1666 | Fail |
| C172P | Straight | Gust | −0.0002 | 0.3743 | 5.0001 | 0.5120 | Pass |
| C172P | Bend | Calm | +0.0344 | 3.3888 | 6.7377 | 4.9230 | Fail |
| C172P | Bend | East | +0.0364 | 3.3440 | 6.7311 | 4.9946 | Fail |
| C172P | Bend | Headwind | +0.5404 | 3.4303 | 24.0610 | 3.3878 | Fail |
| C172P | Bend | Gust | +0.0316 | 3.3011 | 6.5330 | 4.8487 | Fail |
| X8 | Straight | Calm | +0.0001 | 0.0037 | 5.0001 | 0.0036 | Pass |
| X8 | Straight | East | +0.0394 | 0.0590 | 5.0001 | 0.0040 | Pass |
| X8 | Straight | Headwind | +0.7618 | 1.0017 | 15.3159 | 0.0026 | Fail |
| X8 | Straight | Gust | +0.0019 | 0.0120 | 5.0001 | 0.0089 | Pass |
| X8 | Bend | Calm | +0.0016 | 0.0580 | 5.0001 | 0.0598 | Pass |
| X8 | Bend | East | +0.0218 | 0.0643 | 5.0001 | 0.0682 | Pass |
| X8 | Bend | Headwind | +0.7598 | 1.0008 | 15.2515 | 0.1218 | Fail |
| X8 | Bend | Gust | −0.0004 | 0.0520 | 5.0001 | 0.0511 | Pass |

All four C172P bends exceeded the final lateral tracking limit. Both
shapes on both models exceeded the full-trace position limit in headwind.
X8 met all tracking limits in calm, east wind and gust on both shapes.

## Reproduce and inspect

Install JSBSim in the project environment and prepare the
[pinned X8 model cache](jsbsim_maneuvers.md#skywalker-x8). Use a new output
directory. The command returns status 1 for the observed campaign because
seven cases failed qualification, and saves every case.

```bash
.venv/bin/python scripts/qualify_trajectory_controller.py \
  --x8-root results/jsbsim-models/x8-swarmtraj-v1 \
  --output-dir results/trajectory-controller-qualification/reproduction

TRAJECTORY_QUALIFICATION_EVIDENCE=results/trajectory-controller-qualification/reproduction \
  ./scripts/test.sh tests/test_trajectory_qualification_integration.py
```

The measured runs used JSBSim 1.3.3 and are saved under
`results/trajectory-controller-qualification/campaign-v2/`. Each row maps to
`evidence/{model}-{shape}-{wind_case}.json` in the campaign directory.
Shape keys are `straight` and `gentle_bend`. Wind keys are `calm`,
`steady_east`, `headwind` and `lateral_gust`. Each trace records model
asset digests, profile digest, controller settings and trim commands, and the
immutable timed reference digest. `summary.json` indexes all 16 runs and
`limits.json` records their common thresholds and model-specific bounds.

| Model | Shape | Trajectory SHA-256 |
| --- | --- | --- |
| C172P | Straight | `8ce1681d7088712efbc45a01198de471a5d645a67ed66203805aa98335fe3104` |
| C172P | Bend | `5950a7b8c5b48e4c3fc57c545d46a5cc9add8065a9e91aba8bb31a3c351b43a0` |
| X8 | Straight | `673243da311509e5bebd7d1a970adc6cb2ecac73743d09bd9228877ad6550e9a` |
| X8 | Bend | `005d4c27478bebeaf65b7310cf40c948fe6798718cead122a530ef53cf564e50` |

The sampled physical criteria cover airspeed, bank, roll rate, air-relative
flight-path angle and rate, vertical speed and acceleration, thrust
acceleration, lift divided by weight, and loaded stall margin. Rate checks
use consecutive sample differences. The C172P airspeed range is 38–50 m/s
and X8's is 16–24 m/s. Both use ±30° bank and ±8° air-relative flight-path
angle. The evidence includes the full numerical bounds.

These measurements characterize the simulated aircraft and controller for
these references, initial conditions and wind profiles. The finite sampling
interval limits the precision of the interpolated crossing. The envelope
checks leave intersample extrema, independent airbrake acceleration and
structural load distribution unassessed. The bench uses ideal own-state
measurements in JSBSim and approximate aircraft profiles for the limits.
