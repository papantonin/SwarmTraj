"""Validate one civilian, two-aircraft parallel survey case in JSBSim."""

import argparse
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import sys

import numpy as np

from swarm_sim.trajectory2d.wind_forecast import WindForecast, load_wind_forecast


DURATION_S = 30.
RATE_HZ = 100
TIME_S = np.arange(int(DURATION_S * RATE_HZ) + 1) / RATE_HZ
TIME_S.setflags(write=False)
CLOCK_TOLERANCE_S = 1e-8
TRUE_WIND_NE_M_S = (0., 2.)
REFERENCE_AIRSPEED_M_S = 44.
INITIAL_ALTITUDE_M = 100.
EQUATORIAL_RADIUS_M = 6_378_137.
STRIP_SPACING_M = 120.
INITIAL_POSITION_TOLERANCE_M = 0.05
MAX_CROSS_TRACK_M = 10.
MIN_CENTER_DISTANCE_M = 60.
GROUND_SPEED_LIMIT_M_S = 75.
DEFAULT_FORECAST = WindForecast((0., 2.), 0., 0., 30., 0., "Nominal synthetic survey forecast")
REQUIRED_ENVELOPE_CHECKS = frozenset({
    "airspeed", "bank", "bank_rate", "flight_path", "flight_path_rate", "vertical_speed",
    "vertical_acceleration", "load", "stall_margin", "thrust_acceleration",
})


def _samples(values, shape, label):
    samples = np.asarray(values, dtype=float)
    if samples.shape != shape or not np.isfinite(samples).all():
        raise ValueError(f"{label} must contain finite values with shape {shape}")
    return samples


def _clock(values):
    time = _samples(values, TIME_S.shape, "sample clock")
    if np.any(np.diff(time) <= 0.) or np.max(np.abs(time - TIME_S)) > CLOCK_TOLERANCE_S:
        raise ValueError("sample clock must cover every 100 Hz tick from 0 to 30 s")
    return time


def evaluate_separation(time_a, positions_a, time_b, positions_b):
    """Return sampled ECEF separation and interval evidence conditional on the speed cap."""
    time_a, time_b = _clock(time_a), _clock(time_b)
    if not np.array_equal(time_a, time_b):
        raise ValueError("aircraft sample clocks disagree")
    shape = (TIME_S.size, 3)
    first = _samples(positions_a, shape, "first ECEF trace")
    second = _samples(positions_b, shape, "second ECEF trace")
    dt = np.diff(time_a)
    distance = np.linalg.norm(first - second, axis=1)
    chord_speeds = [np.linalg.norm(np.diff(position, axis=0), axis=1) / dt
                    for position in (first, second)]
    peak_chord_speeds = [float(speed.max()) for speed in chord_speeds]
    speed_check_passed = max(peak_chord_speeds) <= GROUND_SPEED_LIMIT_M_S
    # Relative distance can shrink at most twice the per-aircraft speed cap.
    # Average the two endpoint bounds, whose elapsed times sum to the interval.
    lower_bounds = np.maximum(0., (
        (distance[:-1] + distance[1:]) / 2. - GROUND_SPEED_LIMIT_M_S * dt
    ))
    if not np.isfinite(distance).all() or not all(np.isfinite(peak_chord_speeds)):
        raise ValueError("ECEF distance or speed overflow")
    worst_interval = int(lower_bounds.argmin())
    return {
        "passed": bool(speed_check_passed and distance.min() >= MIN_CENTER_DISTANCE_M
                       and lower_bounds[worst_interval] >= MIN_CENTER_DISTANCE_M),
        "initial_sampled_distance_m": float(distance[0]),
        "minimum_sampled_distance_m": float(distance.min()),
        "sampled_distance_m": distance.tolist(),
        "interval_lower_bound_m": float(lower_bounds[worst_interval]),
        "interval_lower_bounds_m": lower_bounds.tolist(),
        "worst_interval_start_index": worst_interval,
        "peak_ecef_chord_speeds_m_s": peak_chord_speeds,
        "chord_speed_check_passed": speed_check_passed,
        "bound_is_conditional_on_continuous_speed_limit": True,
    }


def _references(forecast):
    if forecast.valid_until_s < DURATION_S:
        raise ValueError("forecast validity must cover the full survey")
    north, east = forecast.velocity_xy_mps
    if abs(east) >= REFERENCE_AIRSPEED_M_S:
        raise ValueError("forecast crosswind leaves no northward airspeed")
    heading_rad = -math.asin(east / REFERENCE_AIRSPEED_M_S)
    groundspeed = REFERENCE_AIRSPEED_M_S * math.cos(heading_rad) + north
    if groundspeed <= 0. or groundspeed > GROUND_SPEED_LIMIT_M_S:
        raise ValueError("forecast groundspeed lies outside the northbound survey case")
    longitude_offset = math.degrees(STRIP_SPACING_M / (EQUATORIAL_RADIUS_M + INITIAL_ALTITUDE_M))
    for longitude in (0., longitude_offset):
        yield {
            "latitude_deg": 0.,
            "longitude_deg": longitude,
            "heading_deg": math.degrees(heading_rad) % 360.,
            "ground_track_deg": 0.,
            "expected_groundspeed_m_s": groundspeed,
            "straight_local_north_reference_m": (TIME_S * groundspeed).tolist(),
            "straight_local_east_reference_m": 0.,
            "altitude_m": INITIAL_ALTITUDE_M,
        }


def _jsonable(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, dict):
        return {key: _jsonable(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [_jsonable(item) for item in value]
    return value


def _measure_aircraft(record, run_survey_leg):
    reference = record["reference"]
    longitude = reference["longitude_deg"]
    result = run_survey_leg(reference["heading_deg"], longitude, TRUE_WIND_NE_M_S)
    time = _clock(result["time_s"])
    position = _samples(result["earth_fixed_position_xyz_m"], (TIME_S.size, 3), "ECEF trace")
    record.update(time_s=time.tolist(), earth_fixed_position_xyz_m=position.tolist())

    angle = math.radians(longitude)
    east_axis = np.array([-math.sin(angle), math.cos(angle), 0.])
    start = (EQUATORIAL_RADIUS_M + INITIAL_ALTITUDE_M) * np.array(
        [math.cos(angle), math.sin(angle), 0.]
    )
    initial_error = float(np.linalg.norm(position[0] - start))
    cross_track = position @ east_axis
    maximum = float(np.max(np.abs(cross_track)))
    record.update(
        initial_position_error_m=initial_error,
        signed_cross_track_m=cross_track.tolist(),
        max_abs_cross_track_m=maximum,
    )
    checks = _jsonable(result.get("sampled_envelope_checks"))
    passed = _jsonable(result.get("sampled_envelope_passed"))
    if not isinstance(checks, dict) or any(type(check) is not bool for check in checks.values()):
        raise ValueError("missing or invalid sampled envelope evidence")
    record["sampled_envelope_checks"] = checks
    missing_checks = REQUIRED_ENVELOPE_CHECKS - checks.keys()
    if missing_checks:
        raise ValueError(f"missing sampled envelope checks: {', '.join(sorted(missing_checks))}")
    if type(passed) is not bool:
        raise ValueError("missing or invalid sampled envelope outcome")
    if passed != all(checks.values()):
        raise ValueError("sampled envelope summary disagrees with its checks")
    record["sampled_envelope_passed"] = passed
    provider_cross_track = _jsonable(result["cross_track"])
    json.dumps(provider_cross_track, allow_nan=False)
    record["provider_air_heading_line_cross_track"] = provider_cross_track
    for key in ("jsbsim", "sampled_airspeed_range_m_s", "sampled_altitude_range_m",
                "peak_wind_readback_component_error_m_s"):
        if key in result:
            evidence = _jsonable(result[key])
            json.dumps(evidence, allow_nan=False)
            record[key] = evidence
    trace = result.get("trace", {})
    measured_samples = {
        key: _jsonable(values) for key, values in trace.items()
        if key not in {"time_s", "earth_fixed_position_xyz_m", "ground_velocity_ned_m_s"}
    }
    if measured_samples:
        json.dumps(measured_samples, allow_nan=False)
        record["other_observed_samples"] = measured_samples
    if "ground_velocity_ned_m_s" not in trace:
        raise ValueError("missing sampled ground velocity evidence")
    velocity = _samples(trace["ground_velocity_ned_m_s"], position.shape, "ground velocity trace")
    peak_speed = float(np.linalg.norm(velocity, axis=1).max())
    if not math.isfinite(peak_speed):
        raise ValueError("ground velocity norm overflow")
    speed_passed = peak_speed <= GROUND_SPEED_LIMIT_M_S
    record.update(ground_velocity_ned_m_s=velocity.tolist(),
                  peak_sampled_ground_speed_m_s=peak_speed,
                  sampled_ground_speed_check_passed=speed_passed)
    record["passed"] = bool(passed and initial_error <= INITIAL_POSITION_TOLERANCE_M
                            and maximum <= MAX_CROSS_TRACK_M and speed_passed)


def validate_survey_fleet(forecast_path=None):
    """Run both independent simulations and report any unavailable evidence."""
    report = {
        "schema": "swarmtraj-civilian-survey-fleet-v1",
        "status": "technical_failure",
        "time_s": TIME_S.tolist(),
        "sample_rate_hz": RATE_HZ,
        "duration_s": DURATION_S,
        "true_wind_ne_m_s": TRUE_WIND_NE_M_S,
        "forecast_axes": "world X is north, world Y is east, flow-to",
        "cross_track_basis": "Signed ECEF projection onto each own reference meridian's east normal.",
        "wind_forecast": None,
        "wind_forecast_sha256": None,
        "wind_forecast_input": str(forecast_path) if forecast_path is not None else "explicit built-in",
        "acceptance_limits": {
            "initial_position_tolerance_m": INITIAL_POSITION_TOLERANCE_M,
            "max_abs_cross_track_m": MAX_CROSS_TRACK_M,
            "min_center_distance_m": MIN_CENTER_DISTANCE_M,
            "per_aircraft_ground_speed_limit_m_s": GROUND_SPEED_LIMIT_M_S,
        },
        "speed_limit_basis": (
            "The illustrative C172P envelope has a 50 m/s airspeed ceiling. Its sum with "
            "the 2 m/s true wind leaves 23 m/s below the 75 m/s ECEF speed cap. "
            "Measured velocity and chord speeds provide sampled checks. "
            "The interval bound assumes the limit holds throughout each integration step."
        ),
        "obstacles": [],
        "aircraft": [],
        "separation": None,
        "errors": [],
    }
    try:
        forecast = DEFAULT_FORECAST if forecast_path is None else load_wind_forecast(forecast_path)
        report["wind_forecast"] = forecast.record()
        canonical = json.dumps(report["wind_forecast"], sort_keys=True, separators=(",", ":"))
        report["wind_forecast_sha256"] = sha256(canonical.encode("utf-8")).hexdigest()
        report["aircraft"] = [
            {"id": aircraft_id, "model": "c172p", "reference": reference,
             "passed": None, "sampled_envelope_checks": None, "sampled_envelope_passed": None,
             "max_abs_cross_track_m": None, "sampled_ground_speed_check_passed": None, "error": None}
            for aircraft_id, reference in enumerate(_references(forecast), start=1)
        ]
        from jsbsim_survey_flight import run_survey_leg
    except Exception as exc:
        report["errors"].append(f"{type(exc).__name__}: {exc}")
        return report

    for aircraft in report["aircraft"]:
        try:
            _measure_aircraft(aircraft, run_survey_leg)
        except Exception as exc:
            aircraft["error"] = f"{type(exc).__name__}: {exc}"
            report["errors"].append(f"Aircraft {aircraft['id']}: {aircraft['error']}")
    if all("earth_fixed_position_xyz_m" in aircraft for aircraft in report["aircraft"]):
        traces = [aircraft[key] for aircraft in report["aircraft"]
                  for key in ("time_s", "earth_fixed_position_xyz_m")]
        try:
            report["separation"] = evaluate_separation(*traces)
        except ValueError as exc:
            report["errors"].append(str(exc))
    if not report["errors"]:
        passed = report["separation"]["passed"] and all(a["passed"] for a in report["aircraft"])
        report["status"] = "passed" if passed else "failed"
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--wind-forecast", type=Path, help="Frozen v1 forecast JSON (default: synthetic 2 m/s east)")
    parser.add_argument("--output", type=Path, help="JSON evidence path (default: stdout)")
    args = parser.parse_args(argv)
    if args.output is None:
        # JSBSim's native startup banner uses stdout.
        os.environ["JSBSIM_DEBUG"] = "0"
    report = validate_survey_fleet(args.wind_forecast)
    evidence = json.dumps(report, indent=2, allow_nan=False) + "\n"
    try:
        if args.output is None:
            sys.stdout.write(evidence)
        else:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(evidence, encoding="utf-8")
    except OSError as exc:
        print(f"Could not write survey evidence: {exc}", file=sys.stderr)
        return 2
    return {"passed": 0, "failed": 1, "technical_failure": 2}[report["status"]]


if __name__ == "__main__":
    raise SystemExit(main())
