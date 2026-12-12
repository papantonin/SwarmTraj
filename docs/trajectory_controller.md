# Timed trajectory input for a civil survey

The [offline qualification guide](trajectory_controller_qualification.md)
describes the straight and gently bending survey cases and their measured
gate evidence.

The survey archive stores timestamped positions for each survey strip.
`load_controller_trajectory(path, aircraft_id, capability=TIMED_TRAJECTORY_CAPABILITY)`
validates the archive and projects it to one immutable controller input. The
projection contains the selected ID, its geodetic origin, local north, east
and up displacements in metres, times in seconds, and the trajectory and
source digests.

An adapter must declare `timed_position_neu_v1` before receiving the
projection. A missing declaration, heading-only control or untimed waypoint
control fails the capability check before simulator startup. The JSBSim
experiment runs a single aircraft per invocation.

The bench constructs an in-memory trajectory using the same position and time
contract. It reads the aircraft's own elapsed JSBSim clock each step,
interpolates the north position, derives the nominal speed from the current
segment, and supplies that reference and the measured own state to the
existing JSBSim controller. The starting east displacement applies to the
simulated pose. The calm offset replay below uses a straight, level
reference at the bench's equatorial origin.

## Reproduce the calm offset runs

With JSBSim installed in the project environment, run the bundled C172P and
the X8 with the pinned model cache described in the [maneuver bench guide](jsbsim_maneuvers.md#skywalker-x8).

```bash
mkdir -p results/trajectory-controller
.venv/bin/python scripts/replay_trajectory_controller.py --model c172p \
  --lateral-offset-m 5 --output results/trajectory-controller/c172p-5m.json
.venv/bin/python scripts/replay_trajectory_controller.py --model x8 \
  --x8-root results/jsbsim-models/x8-swarmtraj-v1 \
  --lateral-offset-m 5 --output results/trajectory-controller/x8-5m.json
```

## Reading the replay evidence

For the straight northbound reference, signed cross-track error is measured
east displacement minus nominal east displacement, in the same local frame.
The time-aligned 3D position error is the Euclidean distance between the
measured and reference positions at the same elapsed time. It includes
along-track and altitude error. Sustained cross-track recovery requires all
samples in the final 5 s of the 30 s replay to be within 1 m of the reference
line. The measured initial displacement must agree with the signed offset
request within 0.1 m.

Both models passed at a measured initial offset of 5.00009 m east. These
results use JSBSim 1.3.3 and 1,501 samples per run at 50 Hz. Signed
cross-track error was independently recalculated from the measured and
reference east positions.

| Model and nominal speed | 5 s | 10 s | 15 s | 20 s | 25 s | 30 s |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| C172P, 44 m/s | +1.546 m | −2.441 m | +0.001 m | +0.935 m | −0.461 m | −0.388 m |
| X8, 20 m/s | +0.377 m | −0.326 m | +0.055 m | +0.004 m | −0.004 m | +0.001 m |

| Model | First sample within 1 m | Start of sustained recovery through 30 s | Final 5 s peak absolute cross-track | Final time-aligned 3D error |
| --- | ---: | ---: | ---: | ---: |
| C172P | 5.42 s | 19.66 s | 0.6542 m | 0.3900 m |
| X8 | 4.28 s | 4.28 s | 0.00360 m | 0.00090 m |

The C172P's first entry was transient, with a later overshoot. The X8 stayed
within 1 m after its first entry. Peak time-aligned 3D error was 5.00009 m
for each model, at startup. The pass criterion applies to sampled cross-track
recovery in this specific simulation. Time-aligned errors are descriptive
measurements.
