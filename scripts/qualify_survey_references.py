"""Run the frozen offline qualification matrix for parallel civilian survey references."""

import argparse
from dataclasses import asdict
from hashlib import sha256
from importlib.metadata import version
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np

from compare_wind_tracking import AUTOPILOT_FILE, AUTOPILOT_SHA256, BINDINGS, PROFILE_PATH, score
from jsbsim_survey_flight import WIND_FILTER_WEIGHT
from jsbsim_wind import air_velocity_ne
from replay_survey_reference import (
    MAX_LOCAL_TIMING_ERROR_S,
    MAX_TIMED_POSITION_ERROR_M,
    WindCase,
    _local_frame,
    _tracking_metrics,
    replay,
)
from swarm_sim.trajectory2d.aircraft_profiles import load_aircraft_profile
from swarm_sim.trajectory2d.survey_reference import load_survey_reference
from validate_survey_fleet import (
    EQUATORIAL_RADIUS_M,
    GROUND_SPEED_LIMIT_M_S,
    INITIAL_ALTITUDE_M,
    INITIAL_POSITION_TOLERANCE_M,
    MAX_CROSS_TRACK_M,
    MIN_CENTER_DISTANCE_M,
    REFERENCE_AIRSPEED_M_S,
    REQUIRED_ENVELOPE_CHECKS,
    TIME_S,
    _clock,
    _samples,
    evaluate_separation,
)


# Case name, base north/east flow, and peak east gust in m/s.
WIND_CASES = (
    ("known_wind", 0., 2., 0.),
    ("headwind_discrepancy", -2., 2., 0.),
    ("crosswind_discrepancy", 0., 4., 0.),
    ("east_gust", 0., 2., 2.),
)
GUST_START_S = 10.
GUST_DURATION_S = 5.

# Fixed synthetic sphere 650 m north and midway between the 120 m survey lines.
# ECEF at the equatorial origin uses axes up, east, north.
OBSTACLE_ECEF_M = (EQUATORIAL_RADIUS_M + INITIAL_ALTITUDE_M, 60., 650.)
OBSTACLE_RADIUS_M = 15.
MIN_OBSTACLE_CLEARANCE_M = 10.
WIND_READBACK_TOLERANCE_M_S = 1e-9
SECONDARY_MODEL = "c172r"
REPO_ROOT = Path(__file__).resolve().parents[1]
EXPECTED_FORECAST_NE_M_S = (0., 2.)
WIRED_C172P_SHA256 = "06f7169bddae5734ad880c4f29f172f83f1502fc38d64f48ad66103df5116535"
REPLAY_LIMITS = {
    "initial_position_tolerance_m": INITIAL_POSITION_TOLERANCE_M,
    "max_timed_position_error_m": MAX_TIMED_POSITION_ERROR_M,
    "max_abs_lateral_error_m": MAX_CROSS_TRACK_M,
    "max_abs_local_timing_error_s": MAX_LOCAL_TIMING_ERROR_S,
    "min_center_distance_m": MIN_CENTER_DISTANCE_M,
    "ground_speed_limit_m_s": GROUND_SPEED_LIMIT_M_S,
}
TRACKING_LIMITS = (
    ("initial_position", "initial_position_error_m", INITIAL_POSITION_TOLERANCE_M),
    ("timed_3d_position", "max_timed_position_error_m", MAX_TIMED_POSITION_ERROR_M),
    ("lateral", "max_abs_lateral_error_m", MAX_CROSS_TRACK_M),
    ("local_timing", "max_abs_local_timing_error_s", MAX_LOCAL_TIMING_ERROR_S),
    ("ground_speed", "peak_sampled_ground_speed_m_s", GROUND_SPEED_LIMIT_M_S),
)


def matrix():
    return tuple(
        (name, WindCase(north_m_s=north, east_m_s=east, gust_east_m_s=gust,
                        gust_start_s=GUST_START_S, gust_duration_s=GUST_DURATION_S))
        for name, north, east, gust in WIND_CASES
    )


def evaluate_obstacle(time_s, positions_ecef_m):
    """Bound center-to-surface clearance throughout all measured intervals."""
    time = _clock(time_s)
    position = _samples(positions_ecef_m, (TIME_S.size, 3), "ECEF trace")
    dt = np.diff(time)
    chord_speed = np.linalg.norm(np.diff(position, axis=0), axis=1) / dt
    distance = np.linalg.norm(position - OBSTACLE_ECEF_M, axis=1)
    if not (np.isfinite(chord_speed).all() and np.isfinite(distance).all()):
        raise ValueError("obstacle distance or chord speed overflow")
    # Distance to the sphere center is 1-Lipschitz. Averaging the two
    # endpoint inequalities bounds its minimum under the continuous speed cap.
    lower = np.maximum(
        0., (distance[:-1] + distance[1:] - GROUND_SPEED_LIMIT_M_S * dt) / 2.,
    ) - OBSTACLE_RADIUS_M
    worst = int(lower.argmin())
    sampled = float(distance.min() - OBSTACLE_RADIUS_M)
    bound = float(lower[worst])
    peak_speed = float(chord_speed.max())
    return {
        "passed": (peak_speed <= GROUND_SPEED_LIMIT_M_S
                   and min(sampled, bound) >= MIN_OBSTACLE_CLEARANCE_M),
        "minimum_sampled_clearance_m": sampled,
        "interval_lower_bound_m": bound,
        "worst_interval_start_s": float(time[worst]),
        "peak_ecef_chord_speed_m_s": peak_speed,
    }


def supplemental_sensitivity():
    """Hold the same straight ground line in a single stock C172R simulator."""
    import jsbsim

    from jsbsim_aircraft_bindings import AircraftBinding, fingerprint_model
    from swarm_sim.trajectory2d import Config
    from validate_jsbsim_replay import DT_S, METRES_PER_FOOT, conventional_adapter, read_wind

    if version("jsbsim") != "1.3.3":
        raise ValueError("the pinned C172R sensitivity fixture requires JSBSim 1.3.3")
    bindings = REPO_ROOT / "examples/scenarios/jsbsim_c172_mix_bindings.json"
    record = next(row for row in json.loads(bindings.read_text())["aircraft"]
                  if row["model"] == SECONDARY_MODEL)
    profile = load_aircraft_profile(REPO_ROOT / "examples/aircraft/c172r_jsbsim_approx.json")
    if record["profile_sha256"] != profile.sha256:
        raise ValueError("C172R sensitivity profile fingerprint mismatch")
    root = Path(jsbsim.get_default_root_dir())
    assets = fingerprint_model(root, SECONDARY_MODEL, record["assets"])
    binding = AircraftBinding(
        record["drone_id"], profile.sha256, "conventional", SECONDARY_MODEL,
        root, assets, record["settings"],
    )
    config = profile.apply(Config())
    factory = conventional_adapter(binding, jsbsim)
    # This supplemental adapter trims in calm and initializes a single
    # straight line. Use a five-second ramp to avoid a wind step at engagement.
    times = np.arange(round(TIME_S[-1] / DT_S) + 1) * DT_S
    initial = [0., 0., INITIAL_ALTITUDE_M, REFERENCE_AIRSPEED_M_S, 0., 0., 0.]
    reference = np.tile(initial, (times.size, 1))
    reference[:, 0] = times * np.sqrt(REFERENCE_AIRSPEED_M_S**2 - 2.**2)
    cases = []
    for name, wind in matrix():
        row = {"name": name, "wind_case": asdict(wind)}
        cases.append(row)
        try:
            plan = SimpleNamespace(flight_states=reference[:1], drone_id=binding.drone_id)
            aircraft = factory(jsbsim, root, plan, config)
            states = [aircraft.observe()]
            max_readback_error = 0.
            for step, (time_s, target_wind) in enumerate(zip(times[1:], wind.injected_steps(times))):
                fraction = min(time_s / 5., 1.)
                factor = fraction**2 * (3. - 2. * fraction)
                expected = target_wind * factor
                for axis, speed in zip(("north", "east", "down"), expected):
                    aircraft.fdm[f"atmosphere/wind-{axis}-fps"] = speed / METRES_PER_FOOT
                aircraft.advance(reference[step], 0., states[-1])
                states.append(aircraft.observe())
                max_readback_error = max(max_readback_error, *(
                    abs(actual - requested)
                    for actual, requested in zip(read_wind(aircraft.fdm), expected)
                ))
            positions = np.array([[state["x_m"], state["y_m"], state["altitude_m"]]
                                  for state in states])
            errors = positions - reference[:, :3]
            row.update(
                status="measured",
                sample_count=len(states),
                max_wind_readback_error_m_s=max_readback_error,
                max_lateral_error_m=float(np.abs(errors[:, 1]).max()),
                max_position_error_m=float(np.linalg.norm(errors, axis=1).max()),
                terminal_along_track_error_m=float(errors[-1, 0]),
            )
        except Exception as exc:
            row.update(status="technical_failure", error=f"{type(exc).__name__}: {exc}")
    return {
        "scope": "single straight leg, stock C172R conventional adapter, 5 s ramp from calm",
        "jsbsim_version": version("jsbsim"),
        "binding": binding.record(),
        "duration_s": float(TIME_S[-1]),
        "cases": cases,
    }


def check_control_provenance(row, reference, velocity, sampled_wind, local_wind):
    """Reconstruct per-step requests from the archived leg and own measured state."""
    trace = row["trace"]
    controls = row.get("step_controls")
    if not isinstance(controls, list) or len(controls) != TIME_S.size - 1:
        raise ValueError("missing full-horizon control provenance")
    count = len(controls)
    heading = np.rad2deg(np.asarray(reference["air_reference"])[:-1, 1]) % 360.
    cruise = reference["initial_state"]["airspeed_m_s"]
    expected_heading = heading
    expected_speed = np.full(count, cruise)
    if local_wind:
        channels = {
            key: _samples(trace[key], TIME_S.shape, key)
            for key in ("angle_of_attack_deg", "sideslip_deg", "bank_deg", "pitch_deg",
                        "heading_deg", "airspeed_m_s")
        }
        estimates = np.zeros((count, 2))
        previous = np.zeros(2)
        for index in range(count):
            air = air_velocity_ne({key: samples[index] for key, samples in channels.items()})
            residual = velocity[index, :2] - air
            previous = (1. - WIND_FILTER_WEIGHT) * previous + WIND_FILTER_WEIGHT * residual
            estimates[index] = previous
        time = np.asarray(reference["time_s"])
        position = np.asarray(reference["position_neu_m"])
        air_request = np.diff(position[:, :2], axis=0) / np.diff(time)[:, None] - estimates
        expected_speed = np.linalg.norm(air_request, axis=1)
        expected_heading = np.rad2deg(np.arctan2(air_request[:, 1], air_request[:, 0])) % 360.
        saved_estimates = _samples([step["estimated_wind_ne_m_s"] for step in controls],
                                   (count, 2), "local wind estimates")
        error = estimates - sampled_wind[:-1, :2]
        saved_error = _samples(row["estimated_minus_observed_wind_ne_m_s"], error.shape,
                               "local wind estimate errors")
        if (not np.allclose(saved_estimates, estimates, rtol=0., atol=1e-10)
                or not np.allclose(saved_error, error, rtol=0., atol=1e-10)
                or not np.isclose(row["peak_wind_estimate_error_m_s"],
                                  np.linalg.norm(error, axis=1).max(), rtol=0., atol=1e-10)):
            raise ValueError("local wind estimates differ from own-state provenance")
    elif (any(step["estimated_wind_ne_m_s"] is not None for step in controls)
          or row["estimated_minus_observed_wind_ne_m_s"] is not None
          or row["peak_wind_estimate_error_m_s"] is not None):
        raise ValueError("baseline control provenance contains local wind estimates")
    heading_defined = expected_speed > 1e-6
    if any((step["requested_heading_deg"] is not None) != defined
           or step["applied_airspeed_setpoint_m_s"] is not None
           for step, defined in zip(controls, heading_defined, strict=True)):
        raise ValueError("requested heading or applied airspeed provenance is inconsistent")
    applied_heading = np.where(heading_defined, expected_heading, heading)
    for key, expected in (
        ("archived_heading_deg", heading),
        ("requested_heading_deg", expected_heading[heading_defined]),
        ("applied_heading_setpoint_deg", applied_heading),
        ("requested_airspeed_m_s", expected_speed),
        ("trim_throttle_command_norm", np.repeat(trace["throttle_norm"][0], count)),
    ):
        observed = [step[key] for step in controls if step[key] is not None]
        measured = _samples(observed, expected.shape, key)
        delta = measured - expected
        if key.endswith("heading_deg") or key == "applied_heading_setpoint_deg":
            delta = (delta + 180.) % 360. - 180.
        if np.any(np.abs(delta) > 1e-10):
            raise ValueError(f"{key} differs from control provenance")
    throttle = _samples(trace["throttle_norm"], TIME_S.shape, "measured throttle")
    if not np.all(throttle == throttle[0]):
        raise ValueError("measured throttle differs from held trim")


def check_replay(report, digest, plan, wind, *, local_wind=False):
    """Require complete replay evidence and independently evaluate the obstacle."""
    if report.get("status") not in {"passed", "failed"}:
        raise ValueError(f"replay incomplete: {report.get('errors') or report.get('status')}")
    if (report.get("local_wind") is not local_wind or "selected_aircraft_id" not in report
            or report["selected_aircraft_id"] is not None):
        raise ValueError("replay mode differs from the requested fleet qualification")
    if (report.get("plan_sha256") != digest or report.get("reference_sha256") != plan["sha256"]
            or report.get("reference_shape") != plan["shape"]
            or report.get("wind_forecast") != plan["wind_forecast"]
            or report.get("wind_case") != asdict(wind)
            or report.get("acceptance_limits") != REPLAY_LIMITS or report.get("errors") != []):
        raise ValueError("replay input identity or limits differ from the frozen case")
    time = _clock(report["time_s"])
    expected_wind = wind.injected_steps(time)
    if (not np.array_equal(report["requested_step_start_time_s"], time[:-1])
            or not np.array_equal(report["requested_step_wind_ned_m_s"], expected_wind)):
        raise ValueError("replay wind schedule differs from the frozen case")
    rows = report["aircraft"]
    if [row.get("aircraft_id") for row in rows] != [1, 2]:
        raise ValueError("replay evidence must contain both survey aircraft")
    failures = []
    obstacles = []
    traces = []
    binding = next(row for row in json.loads(BINDINGS.read_text())["aircraft"]
                   if row["model"] == "c172p")
    profile = load_aircraft_profile(PROFILE_PATH)
    if profile.sha256 != binding["profile_sha256"]:
        raise ValueError("qualification envelope profile differs from the C172P binding")
    expected_model = {
        "aircraft": "c172p", "version": "1.3.3", "model_sha256": binding["assets"],
        "aircraft_profile_sha256": profile.sha256,
        "autopilot_sha256": {AUTOPILOT_FILE: AUTOPILOT_SHA256},
        "wired_aircraft_xml_sha256": WIRED_C172P_SHA256,
    }
    for row, reference in zip(rows, plan["aircraft"], strict=True):
        identifier = row["aircraft_id"]
        if row.get("model") != "c172p" or row.get("jsbsim") != expected_model:
            raise ValueError(f"aircraft {identifier}: replay model provenance differs from the pinned C172P")
        checks = row["checks"]
        expected_checks = {"envelope", *(name for name, _, _ in TRACKING_LIMITS)}
        if set(checks) != expected_checks or any(type(value) is not bool for value in checks.values()):
            raise ValueError(f"aircraft {identifier}: missing or invalid replay gates")
        envelope = row["sampled_envelope_checks"]
        if (not REQUIRED_ENVELOPE_CHECKS <= envelope.keys()
                or any(type(value) is not bool for value in envelope.values())
                or checks["envelope"] != all(envelope.values())):
            raise ValueError(f"aircraft {identifier}: missing or inconsistent envelope evidence")
        for name, metric, limit in TRACKING_LIMITS:
            value = row[metric]
            if (type(value) not in (float, int) or not np.isfinite(value)
                    or value < 0. or checks[name] != (value <= limit)):
                raise ValueError(f"aircraft {identifier}: inconsistent {name} evidence")
        if row["passed"] is not all(checks.values()):
            raise ValueError(f"aircraft {identifier}: inconsistent replay result")
        failures.extend(f"aircraft {identifier}: {name}" for name, passed in checks.items() if not passed)
        failures.extend(
            f"aircraft {identifier}: envelope.{name}" for name, passed in envelope.items() if not passed
        )
        trace = row["trace"]
        measured_time = _clock(trace["time_s"])
        if (not np.array_equal(row["injected_step_start_time_s"], measured_time[:-1])
                or not np.array_equal(row["injected_step_wind_ned_m_s"], expected_wind)):
            raise ValueError(f"aircraft {identifier}: missing or inconsistent injected wind evidence")
        positions = _samples(trace["earth_fixed_position_xyz_m"], (TIME_S.size, 3), "ECEF trace")
        velocity = _samples(trace["ground_velocity_ned_m_s"], (TIME_S.size, 3), "ground velocity")
        if not np.isclose(np.linalg.norm(velocity, axis=1).max(), row["peak_sampled_ground_speed_m_s"],
                          rtol=0., atol=1e-10):
            raise ValueError(f"aircraft {identifier}: ground speed differs from measured trace")
        injected = _samples(trace["wind_readback_ned_m_s"], positions.shape, "wind readback")
        sampled_wind = np.vstack((expected_wind[0], expected_wind))
        if not np.allclose(injected, sampled_wind, rtol=0.,
                           atol=WIND_READBACK_TOLERANCE_M_S):
            raise ValueError(f"aircraft {identifier}: measured wind differs from the frozen schedule")
        check_control_provenance(row, reference, velocity, injected, local_wind)
        envelope_trace = {
            key: _samples(trace[key], (TIME_S.size,), key)
            for key in ("airspeed_m_s", "altitude_m", "bank_deg", "lift_over_weight",
                        "thrust_over_weight")
        }
        measured_envelope = score({
            **envelope_trace, "time_s": measured_time,
            "earth_fixed_position_xyz_m": positions,
            "ground_velocity_ned_m_s": velocity,
            "wind_readback_ned_m_s": injected,
        }, profile, wind_ned_m_s=sampled_wind)["sampled_envelope_checks"]
        if envelope != measured_envelope:
            raise ValueError(f"aircraft {identifier}: envelope gates differ from the measured trace")
        offset, basis = _local_frame(reference["origin"])
        actual = (positions - offset) @ basis.T
        archived = np.asarray(reference["position_neu_m"])
        metrics = _tracking_metrics(time, archived, actual)
        for key, expected in {
            "reference_position_neu_m": archived,
            "observed_position_neu_m": actual,
            **{key: np.asarray(value) for key, value in metrics.items() if isinstance(value, list)},
        }.items():
            measured = _samples(row[key], expected.shape, key)
            if not np.allclose(measured, expected, rtol=0., atol=1e-10):
                raise ValueError(f"aircraft {identifier}: {key} differs from the measured trace")
        if any(not np.isclose(row[metric], metrics[metric], rtol=0., atol=1e-10)
               for _, metric, _ in TRACKING_LIMITS if metric in metrics):
            raise ValueError(f"aircraft {identifier}: tracking metrics differ from measured positions")
        traces.extend((measured_time, positions))
        obstacle = evaluate_obstacle(measured_time, positions)
        obstacles.append({"aircraft_id": identifier, **obstacle})
    pair = evaluate_separation(*traces)
    if report["separation"] != pair:
        raise ValueError("replay pair evidence differs from the measured traces")
    if not pair["passed"]:
        failures.append("pair separation")
    if (report["status"] == "passed") != (not failures):
        raise ValueError("inconsistent fleet replay result")
    failures.extend(f"aircraft {row['aircraft_id']}: obstacle clearance"
                    for row in obstacles if not row["passed"])
    return failures, obstacles


def qualify(paths, *, local_wind=False):
    """Freeze input identities before replaying every case for every valid candidate."""
    cases = matrix()
    mode_options = {"local_wind": True} if local_wind else {}
    manifest = {
        "local_wind": local_wind,
        "forecast_ne_m_s": list(EXPECTED_FORECAST_NE_M_S),
        "cases": [{"name": name, "wind": asdict(wind)} for name, wind in cases],
        "limits": {**REPLAY_LIMITS, "min_obstacle_clearance_m": MIN_OBSTACLE_CLEARANCE_M,
                   "wind_readback_component_tolerance_m_s": WIND_READBACK_TOLERANCE_M_S},
        "required_sampled_envelope_checks": sorted(REQUIRED_ENVELOPE_CHECKS),
        "horizon_s": float(TIME_S[-1]),
        "sample_count": TIME_S.size,
        "obstacle": {"shape": "sphere", "center_ecef_m": OBSTACLE_ECEF_M, "radius_m": OBSTACLE_RADIUS_M},
        "supplemental_model": SECONDARY_MODEL,
        "selection_rule": "smallest qualifying plan file SHA-256, then lexicographic absolute path",
    }
    report = {
        "schema": "swarmtraj-civilian-survey-qualification-v1",
        "scope": "Two independently simulated parallel civilian survey transects, stock JSBSim C172P.",
        "manifest": manifest,
        "assumptions": (
            "Pair and obstacle bounds assume the continuous 75 m/s per-aircraft ECEF center speed cap. "
            "Measured velocity and chord speed enforce sampled consistency. Obstacle clearance uses "
            "center-to-surface distance and pair separation is center-to-center. Envelope, tracking "
            "and timing are sampled. There is no body-volume or certified integration-error bound."
        ),
        "candidates": [],
    }
    inputs = []
    for path in sorted({Path(path).absolute() for path in paths}):
        candidate = {"path": str(path), "cases": [], "status": "technical_failure"}
        report["candidates"].append(candidate)
        try:
            original = path.read_bytes()
            candidate["plan_sha256"] = sha256(original).hexdigest()
            plan = load_survey_reference(path)
            if path.read_bytes() != original:
                raise ValueError("candidate changed while freezing inputs")
            candidate.update(shape=plan["shape"], archive_sha256=plan["sha256"])
            if tuple(plan["wind_forecast"]["velocity_xy_mps"]) != EXPECTED_FORECAST_NE_M_S:
                raise ValueError("candidate forecast must match the frozen known-wind case")
            inputs.append((path, candidate, plan))
        except (OSError, ValueError, TypeError, KeyError, RuntimeError) as exc:
            candidate["error"] = f"{type(exc).__name__}: {exc}"
    for path, candidate, plan in inputs:
        digest = candidate["plan_sha256"]
        for name, wind in cases:
            case = {"name": name, "status": "technical_failure"}
            candidate["cases"].append(case)
            try:
                if sha256(path.read_bytes()).hexdigest() != digest:
                    raise ValueError("candidate changed after the input freeze")
                evidence = replay(path, wind, **mode_options)
                # Guard the campaign artifact against partial or non-JSON evidence.
                json.dumps(evidence, allow_nan=False)
                case["replay"] = evidence
                if sha256(path.read_bytes()).hexdigest() != digest:
                    raise ValueError("candidate changed during replay")
                failures, obstacles = check_replay(evidence, digest, plan, wind, **mode_options)
                case.update(status="failed" if failures else "passed",
                            failures=failures, obstacle_clearance=obstacles)
            except Exception as exc:
                case["error"] = f"{type(exc).__name__}: {exc}"
        statuses = [case["status"] for case in candidate["cases"]]
        if len(statuses) == len(cases) and "technical_failure" not in statuses:
            candidate["status"] = "failed" if "failed" in statuses else "passed"
    return finish_report(report)


def finish_report(report):
    candidates = report["candidates"]
    eligible = [row for row in candidates if row["status"] == "passed"]
    chosen = min(eligible, key=lambda row: (row["plan_sha256"], row["path"]), default=None)
    report["selection"] = None if chosen is None else {
        key: chosen[key] for key in ("path", "plan_sha256", "archive_sha256", "shape")
    }
    report["status"] = ("passed" if chosen else
                        "technical_failure" if not candidates or any(
                            row["status"] == "technical_failure" for row in candidates)
                        else "failed")
    if chosen is None:
        report["failure"] = {
            "reason": "no_qualifying_candidate" if candidates else "no_candidate_files",
            "candidates": [
                {"path": row["path"], "error": row.get("error"), "cases": [
                    {key: case[key] for key in ("name", "failures", "error") if key in case}
                    for case in row["cases"] if case["status"] != "passed"
                ]} for row in candidates
            ],
        }
    try:
        report["supplemental_sensitivity"] = supplemental_sensitivity()
    except Exception as exc:
        report["supplemental_sensitivity"] = {
            "model": SECONDARY_MODEL, "status": "unavailable", "error": f"{type(exc).__name__}: {exc}",
        }
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--candidate", type=Path, required=True, action="append",
                        help="Immutable survey reference JSON. Repeat for each candidate.")
    parser.add_argument("--output", type=Path, required=True, help="New campaign evidence JSON file.")
    parser.add_argument("--local-wind", action="store_true",
                        help="Qualify replay with the opt-in local wind mode.")
    args = parser.parse_args(argv)
    if args.output.exists() or args.output.is_symlink():
        parser.error("--output must be a new file")
    report = qualify(args.candidate, local_wind=args.local_wind)
    try:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("x", encoding="utf-8") as stream:
            json.dump(report, stream, indent=2, allow_nan=False)
            stream.write("\n")
    except (OSError, ValueError) as exc:
        print(f"Could not write survey qualification evidence: {exc}", file=sys.stderr)
        return 2
    return {"passed": 0, "failed": 1, "technical_failure": 2}[report["status"]]


if __name__ == "__main__":
    raise SystemExit(main())
