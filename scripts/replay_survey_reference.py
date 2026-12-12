"""Replay an exported civilian survey reference in independent stock C172P simulations."""

import argparse
from dataclasses import asdict, dataclass
from hashlib import sha256
import json
import math
from pathlib import Path
import sys

import numpy as np

from jsbsim_survey_flight import run_survey_reference
from validate_survey_fleet import (
    EQUATORIAL_RADIUS_M, GROUND_SPEED_LIMIT_M_S, INITIAL_POSITION_TOLERANCE_M,
    MAX_CROSS_TRACK_M, MIN_CENTER_DISTANCE_M, evaluate_separation,
)


MAX_TIMED_POSITION_ERROR_M = 10.
MAX_LOCAL_TIMING_ERROR_S = 1.
WGS84_ECCENTRICITY_SQUARED = 6.69437999014e-3


@dataclass(frozen=True)
class WindCase:
    """Flow-to horizontal wind in m/s, optionally with a raised-cosine gust pulse."""

    north_m_s: float = 0.
    east_m_s: float = 2.
    gust_north_m_s: float = 0.
    gust_east_m_s: float = 0.
    gust_start_s: float = 10.
    gust_duration_s: float = 5.

    def injected_steps(self, time_s):
        """Return the wind held from each integration step's start until its end."""
        if not all(map(math.isfinite, asdict(self).values())):
            raise ValueError("wind case requires finite values")
        if self.gust_start_s < 0. or self.gust_duration_s <= 0.:
            raise ValueError("gust requires a nonnegative start and positive duration")
        phase = np.clip((time_s[:-1] - self.gust_start_s) / self.gust_duration_s, 0., 1.)
        pulse = .5 * (1. - np.cos(2. * np.pi * phase))
        with np.errstate(over="raise"):
            return np.column_stack((
                self.north_m_s + pulse * self.gust_north_m_s,
                self.east_m_s + pulse * self.gust_east_m_s,
                np.zeros_like(pulse),
            ))


def _local_frame(origin):
    lat, lon = map(math.radians, (origin["latitude_deg"], origin["longitude_deg"]))
    sin_lat, cos_lat = math.sin(lat), math.cos(lat)
    sin_lon, cos_lon = math.sin(lon), math.cos(lon)
    up = np.array([cos_lat * cos_lon, cos_lat * sin_lon, sin_lat])
    north = [-sin_lat * cos_lon, -sin_lat * sin_lon, cos_lat]
    east = [-sin_lon, cos_lon, 0.]
    radius = EQUATORIAL_RADIUS_M / math.sqrt(1. - WGS84_ECCENTRICITY_SQUARED * sin_lat**2)
    offset = (radius + origin["altitude_m"]) * up
    offset[2] -= radius * WGS84_ECCENTRICITY_SQUARED * sin_lat
    return offset, np.array([north, east, up])


def _tracking_metrics(time_s, reference, actual):
    delta = actual - reference
    timed_error = np.linalg.norm(delta, axis=1)
    velocity = np.gradient(reference[:, :2], time_s, axis=0)
    speed = np.linalg.norm(velocity, axis=1)
    if np.any(speed <= 0.) or not np.isfinite(speed).all():
        raise ValueError("survey reference requires a nonzero horizontal tangent at every tick")
    tangent = velocity / speed[:, None]
    along = np.sum(delta[:, :2] * tangent, axis=1)
    across = delta[:, 1] * tangent[:, 0] - delta[:, 0] * tangent[:, 1]
    # Convert the local tangent displacement into equivalent delay. Positive is late.
    timing = -along / speed
    checks = {
        "initial_position": bool(timed_error[0] <= INITIAL_POSITION_TOLERANCE_M),
        "timed_3d_position": bool(np.max(timed_error) <= MAX_TIMED_POSITION_ERROR_M),
        "lateral": bool(np.max(np.abs(across)) <= MAX_CROSS_TRACK_M),
        "local_timing": bool(np.max(np.abs(timing)) <= MAX_LOCAL_TIMING_ERROR_S),
    }
    return {
        "checks": checks,
        "initial_position_error_m": float(timed_error[0]),
        "timed_position_error_m": timed_error.tolist(),
        "max_timed_position_error_m": float(np.max(timed_error)),
        "signed_lateral_error_m": across.tolist(),
        "max_abs_lateral_error_m": float(np.max(np.abs(across))),
        "signed_along_track_error_m": along.tolist(),
        "local_timing_error_s": timing.tolist(),
        "max_abs_local_timing_error_s": float(np.max(np.abs(timing))),
    }


def _measure(aircraft, injected, *, local_wind=False):
    time_s = np.array(aircraft["time_s"], dtype=float)
    position = np.array(aircraft["position_neu_m"], dtype=float)
    headings = np.rad2deg(np.array(aircraft["air_reference"], dtype=float)[:, 1]) % 360.
    for samples in (time_s, position, headings):
        samples.setflags(write=False)
    origin = aircraft["origin"]
    options = {}
    if local_wind:
        velocity = np.diff(position[:, :2], axis=0) / np.diff(time_s)[:, None]
        velocity.setflags(write=False)
        options["local_ground_reference_ne"] = velocity
    flight = run_survey_reference(
        headings, origin["latitude_deg"], origin["longitude_deg"], origin["altitude_m"],
        aircraft["initial_state"]["airspeed_m_s"], time_s, injected, **options,
    )
    trace = flight["trace"]
    ecef = np.asarray(trace["earth_fixed_position_xyz_m"])
    offset, basis = _local_frame(origin)
    observed = (ecef - offset) @ basis.T
    metrics = _tracking_metrics(time_s, position, observed)
    ground_speed = np.linalg.norm(trace["ground_velocity_ned_m_s"], axis=1)
    metrics["checks"].update(
        envelope=flight["sampled_envelope_passed"],
        ground_speed=bool(np.max(ground_speed) <= GROUND_SPEED_LIMIT_M_S),
    )
    controls = flight["step_controls"]
    wind_error = None
    if local_wind:
        # These observer comparisons use the wind present in the start sample.
        estimates = np.array([step["estimated_wind_ne_m_s"] for step in controls])
        wind_error = estimates - np.asarray(trace["wind_readback_ned_m_s"])[:-1, :2]
    counts = {
        key: sum(step[key] for step in controls) for key in (
            "airspeed_request_outside_profile", "heading_error_at_stock_limit",
            "altitude_pid_at_stock_limit", "roll_sum_at_stock_limit",
            "pitch_sum_at_stock_limit", "throttle_at_limit",
        )
    }
    return {
        **metrics,
        "passed": all(metrics["checks"].values()),
        "jsbsim": flight["jsbsim"],
        "trace": trace,
        "injected_step_start_time_s": trace["time_s"][:-1],
        "injected_step_wind_ned_m_s": injected.tolist(),
        "reference_position_neu_m": position.tolist(),
        "observed_position_neu_m": observed.tolist(),
        "sampled_envelope_checks": flight["sampled_envelope_checks"],
        "peak_sampled_ground_speed_m_s": float(np.max(ground_speed)),
        "peak_wind_readback_component_error_m_s": flight["peak_wind_readback_component_error_m_s"],
        "max_abs_along_track_error_m": max(map(abs, metrics["signed_along_track_error_m"])),
        "airspeed_request_profile_bounds_m_s": flight["airspeed_request_profile_bounds_m_s"],
        "sampled_airspeed_range_m_s": flight["sampled_airspeed_range_m_s"],
        "step_controls": controls,
        "control_step_counts": counts,
        "estimated_minus_observed_wind_ne_m_s": None if wind_error is None else wind_error.tolist(),
        "peak_wind_estimate_error_m_s": (
            None if wind_error is None else float(np.max(np.linalg.norm(wind_error, axis=1)))
        ),
    }


def replay(plan_path, wind_case=WindCase(), *, local_wind=False):
    """Return replay evidence with status passed, failed, or technical_failure.

    The plan reader validates the archived reference. WindCase independently
    specifies plant truth. The observer scores each sample at its mission time
    and evaluates pair separation from the isolated aircraft's ECEF traces.
    Local wind correction uses the archived horizontal step velocity on straight
    and shallow-bend references. The original replay checks determine acceptance.
    """
    return _replay(plan_path, wind_case, local_wind=local_wind)


def replay_one(plan_path, wind_case=WindCase(), *, aircraft_id=1, local_wind=False):
    """Run just one archived C172P leg with its own fresh stock autopilot."""
    return _replay(plan_path, wind_case, local_wind=local_wind, aircraft_id=aircraft_id)


def _replay(plan_path, wind_case, *, local_wind, aircraft_id=None):
    report = {
        "schema": "swarmtraj-civilian-survey-replay-v1",
        "status": "technical_failure",
        "plan_path": str(plan_path),
        "plan_sha256": None,
        "wind_case": None,
        "local_wind": local_wind,
        "selected_aircraft_id": aircraft_id,
        "speed_control": "Trim throttle held. Requested airspeed is diagnostic only.",
        "control_sample_basis": "Requests use step-start measurements. Stock outputs are read at step end.",
        "position_frame": "Local north/east/up tangent frame at each archived origin",
        "timing_error_basis": "Negative horizontal tangent displacement divided by local reference ground speed",
        "wind_sample_basis": "Each injection starts a held integration step and its read-back is sampled at step end",
        "aircraft": [],
        "separation": None,
        "errors": [],
        "acceptance_limits": {
            "initial_position_tolerance_m": INITIAL_POSITION_TOLERANCE_M,
            "max_timed_position_error_m": MAX_TIMED_POSITION_ERROR_M,
            "max_abs_lateral_error_m": MAX_CROSS_TRACK_M,
            "max_abs_local_timing_error_s": MAX_LOCAL_TIMING_ERROR_S,
            "min_center_distance_m": MIN_CENTER_DISTANCE_M,
            "ground_speed_limit_m_s": GROUND_SPEED_LIMIT_M_S,
        },
    }
    try:
        from swarm_sim.trajectory2d.survey_reference import load_survey_reference

        path = Path(plan_path)
        original = path.read_bytes()
        report["plan_sha256"] = sha256(original).hexdigest()
        plan = load_survey_reference(path)
        if path.read_bytes() != original:
            raise ValueError("survey reference changed while loading")
        if aircraft_id is not None and plan["shape"] != "straight":
            raise ValueError("the single-aircraft A/B experiment requires a straight survey reference")
        aircraft_records = [
            row for row in plan["aircraft"] if aircraft_id is None or row["aircraft_id"] == aircraft_id
        ]
        if not aircraft_records:
            raise ValueError(f"no archived survey aircraft with ID {aircraft_id}")
        time_s = np.array(plan["aircraft"][0]["time_s"], dtype=float)
        injected = wind_case.injected_steps(time_s)
        injected.setflags(write=False)
        report.update(
            reference_sha256=plan["sha256"],
            reference_shape=plan["shape"],
            wind_forecast=plan["wind_forecast"],
            time_s=time_s.tolist(),
            wind_case=asdict(wind_case),
            requested_step_start_time_s=time_s[:-1].tolist(),
            requested_step_wind_ned_m_s=injected.tolist(),
        )
    except Exception as exc:
        report["errors"].append(f"{type(exc).__name__}: {exc}")
        return report

    for aircraft in aircraft_records:
        aircraft_id = aircraft["aircraft_id"]
        row = {"aircraft_id": aircraft_id, "model": aircraft["model"], "passed": None}
        report["aircraft"].append(row)
        try:
            row.update(_measure(aircraft, injected, local_wind=local_wind))
        except Exception as exc:
            row["error"] = f"{type(exc).__name__}: {exc}"
            report["errors"].append(f"Aircraft {aircraft_id}: {row['error']}")
    if report["errors"]:
        return report
    if report["selected_aircraft_id"] is not None:
        report["status"] = "passed" if report["aircraft"][0]["passed"] else "failed"
        return report
    try:
        traces = [row["trace"] for row in report["aircraft"]]
        report["separation"] = evaluate_separation(*(
            trace[key] for trace in traces for key in ("time_s", "earth_fixed_position_xyz_m")
        ))
    except ValueError as exc:
        report["errors"].append(str(exc))
        return report
    passed = report["separation"]["passed"] and all(row["passed"] for row in report["aircraft"])
    report["status"] = "passed" if passed else "failed"
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--wind-north", type=float, default=0., help="Base northward flow in m/s")
    parser.add_argument("--wind-east", type=float, default=2., help="Base eastward flow in m/s")
    parser.add_argument("--gust-north", type=float, default=0., help="Peak northward gust increment in m/s")
    parser.add_argument("--gust-east", type=float, default=0., help="Peak eastward gust increment in m/s")
    parser.add_argument("--gust-start", type=float, default=10., help="Gust start on the mission clock in seconds")
    parser.add_argument("--gust-duration", type=float, default=5., help="Raised-cosine gust duration in seconds")
    parser.add_argument("--local-wind", action="store_true",
                        help="Use own-aircraft wind estimation to correct the archived horizontal course")
    args = parser.parse_args(argv)
    if args.plan.resolve() == args.output.resolve() or (
        args.output.exists() and args.plan.exists() and args.plan.samefile(args.output)
    ):
        parser.error("--output must leave the input plan intact")
    wind = WindCase(args.wind_north, args.wind_east, args.gust_north, args.gust_east,
                    args.gust_start, args.gust_duration)
    report = replay(args.plan, wind, local_wind=args.local_wind)
    try:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, allow_nan=False, indent=2) + "\n", encoding="utf-8")
    except (OSError, ValueError) as exc:
        print(f"Could not write survey replay evidence: {exc}", file=sys.stderr)
        return 2
    return {"passed": 0, "failed": 1, "technical_failure": 2}[report["status"]]


if __name__ == "__main__":
    raise SystemExit(main())
