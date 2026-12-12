"""Diagnose one aircraft in an archived civilian survey bend."""

import argparse
from hashlib import sha256
import json
from pathlib import Path

import numpy as np


DIAGNOSTIC_LIMITS = {"heading_error_deg": .25, "bank_error_deg": .25, "lateral_error_m": 2.}
DWELL_S = .5
CLOCK_TOLERANCE_S = 1e-8


def wrap_deg(angle):
    return (angle + 180.) % 360. - 180.


def first_crossing(time, signal, threshold, dwell=0.):
    """First sample of a strictly above-limit run spanning at least dwell seconds."""
    edges = np.flatnonzero(np.diff(np.r_[False, np.abs(signal) > threshold, False]))
    for start, stop in edges.reshape(-1, 2):
        if time[stop - 1] - time[start] + CLOCK_TOLERANCE_S >= dwell:
            return float(time[start])
    return None


def _array(record, key, shape):
    value = np.asarray(record[key], dtype=float)
    if value.shape != shape or not np.isfinite(value).all():
        raise ValueError(f"{key} must contain finite samples with shape {shape}")
    return value


def _aircraft(record, aircraft_id):
    matches = [row for row in record["aircraft"] if row["aircraft_id"] == aircraft_id]
    if len(matches) != 1:
        raise ValueError(f"expected exactly one record for aircraft {aircraft_id}")
    return matches[0]


def _track(ne):
    return np.rad2deg(np.arctan2(ne[:, 1], ne[:, 0]))


def diagnose(plan_path, replay_path, aircraft_id):
    plan_bytes, replay_bytes = plan_path.read_bytes(), replay_path.read_bytes()
    plan, replay = map(json.loads, (plan_bytes, replay_bytes))
    plan_hash = sha256(plan_bytes).hexdigest()
    if replay["plan_sha256"] != plan_hash:
        raise ValueError("replay does not match the frozen plan file SHA-256")
    if plan["shape"] != "shallow_bend" or plan["schema_version"] != 1:
        raise ValueError("expected a v1 shallow bend reference")
    if replay["schema"] != "swarmtraj-civilian-survey-replay-v1" or replay["errors"]:
        raise ValueError("expected a complete v1 survey replay")
    aircraft = _aircraft(plan, aircraft_id)
    measurement = _aircraft(replay, aircraft_id)
    if aircraft["model"] != measurement["model"]:
        raise ValueError("aircraft models disagree")

    trace = measurement["trace"]
    count = len(aircraft["time_s"])
    time = _array(aircraft, "time_s", (count,))
    actual_time = _array(trace, "time_s", (count,))
    if (count < 2 or time[0] != 0. or np.any(np.diff(time) <= 0.)
            or not np.allclose(time, actual_time, rtol=0., atol=CLOCK_TOLERANCE_S)):
        raise ValueError("reference and measured clocks must match at increasing ticks")
    if plan["air_reference_columns"] != [
        "airspeed_m_s", "air_heading_rad", "flight_path_angle_rad", "bank_rad",
    ]:
        raise ValueError("unexpected air reference columns")
    speed, heading, gamma, bank = _array(aircraft, "air_reference", (count, 4)).T
    reference = _array(aircraft, "position_neu_m", (count, 3))
    origin = aircraft["origin"]
    if origin["latitude_deg"] != 0. or plan["frame"] != "local_neu_displacement":
        raise ValueError("expected an equatorial NEU reference")
    lon = np.deg2rad(origin["longitude_deg"])
    x, y, z = _array(trace, "earth_fixed_position_xyz_m", (count, 3)).T
    observed = np.column_stack((
        z, y * np.cos(lon) - x * np.sin(lon),
        x * np.cos(lon) + y * np.sin(lon) - (6_378_137. + origin["altitude_m"]),
    ))
    delta = observed - reference
    tangent = np.gradient(reference[:, :2], time, axis=0)
    ground_speed = np.linalg.norm(tangent, axis=1)
    if np.any(ground_speed <= 0.):
        raise ValueError("zero reference groundspeed")
    north, east = (tangent / ground_speed[:, None]).T

    forecast = _array(plan["wind_forecast"], "velocity_xy_mps", (2,))
    wind = _array(trace, "wind_readback_ned_m_s", (count, 3))
    ground = _array(trace, "ground_velocity_ned_m_s", (count, 3))[:, :2]
    reference_ground = (speed * np.cos(gamma))[:, None] * np.column_stack((
        np.cos(heading), np.sin(heading),
    )) + forecast
    scheduled = np.rad2deg(heading)
    # Sample i follows the step holding the setpoint from tick i-1.
    held = np.r_[scheduled[0], scheduled[:-1]]
    actual_heading = _array(trace, "heading_deg", (count,))
    actual_bank = _array(trace, "bank_deg", (count,))
    east_residual = ground[:, 1] - reference_ground[:, 1]
    integrated_east = delta[0, 1] + np.r_[
        0., np.cumsum(np.diff(time) * (east_residual[:-1] + east_residual[1:]) / 2.),
    ]
    series = {
        "time_s": time,
        "scheduled_heading_deg": wrap_deg(scheduled),
        "held_heading_setpoint_deg": held % 360.,
        "logged_heading_deg": actual_heading,
        "actual_heading_deg": wrap_deg(actual_heading),
        "heading_error_deg": wrap_deg(actual_heading - held),
        "reference_bank_deg": np.rad2deg(bank),
        "actual_bank_deg": actual_bank,
        "bank_error_deg": actual_bank - np.rad2deg(bank),
        "reference_ground_track_deg": _track(reference_ground),
        "actual_ground_track_deg": _track(ground),
        "actual_air_track_deg": _track(ground - wind[:, :2]),
        "measured_wind_ned_m_s": wind,
        "east_position_error_m": delta[:, 1],
        "integrated_east_velocity_error_m": integrated_east,
        "lateral_error_m": north * delta[:, 1] - east * delta[:, 0],
        "local_timing_error_s": -(north * delta[:, 0] + east * delta[:, 1]) / ground_speed,
        "timed_position_error_m": np.linalg.norm(delta, axis=1),
    }
    for key in ("autopilot_aileron_command_norm", "left_aileron_deg", "right_aileron_deg"):
        series[key] = _array(trace, key, (count,))
    limits = replay["acceptance_limits"]
    gate_limits = {
        "lateral_error_m": limits["max_abs_lateral_error_m"],
        "timed_position_error_m": limits["max_timed_position_error_m"],
    }
    return {
        "plan_file_sha256": plan_hash,
        "replay_file_sha256": sha256(replay_bytes).hexdigest(),
        "aircraft_id": aircraft_id,
        "model": measurement["jsbsim"],
        "archived_replay_status": replay["status"],
        "forecast_wind_ne_m_s": forecast.tolist(),
        "peak_horizontal_wind_forecast_component_error_m_s": float(
            np.max(np.abs(wind[:, :2] - forecast))
        ),
        "peak_east_velocity_integration_residual_m": float(
            np.max(np.abs(delta[:, 1] - integrated_east))
        ),
        "diagnostic_dwell_s": DWELL_S,
        "diagnostic_thresholds": DIAGNOSTIC_LIMITS,
        "sustained_onset_s": {
            key: first_crossing(time, series[key], threshold, DWELL_S)
            for key, threshold in DIAGNOSTIC_LIMITS.items()
        },
        "archived_position_limits_m": gate_limits,
        "first_limit_exceedance_s": {
            key: first_crossing(time, series[key], threshold)
            for key, threshold in gate_limits.items()
        },
        "peak_errors": {
            key: {
                "magnitude": float(np.max(np.abs(series[key]))),
                "time_s": float(time[np.argmax(np.abs(series[key]))]),
            }
            for key in dict.fromkeys((*DIAGNOSTIC_LIMITS, *gate_limits))
        },
        "series": {key: value.tolist() for key, value in series.items()},
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan", type=Path, required=True)
    parser.add_argument("--replay", type=Path, required=True)
    parser.add_argument("--aircraft-id", type=int, default=1)
    parser.add_argument("--output", type=Path, required=True, help="New diagnostic JSON path")
    args = parser.parse_args(argv)
    try:
        report = diagnose(args.plan, args.replay, args.aircraft_id)
        payload = json.dumps(report, allow_nan=False, indent=2)
        with args.output.open("x", encoding="utf-8") as output:
            output.write(payload + "\n")
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.exit(2, f"Survey bend diagnosis failed: {exc}\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
