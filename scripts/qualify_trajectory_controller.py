"""Qualify sampled JSBSim tracking on a single civilian observation transect."""

import argparse
from dataclasses import asdict, dataclass
from itertools import product
import json
from pathlib import Path

import numpy as np

import replay_trajectory_controller as replay
from swarm_sim.trajectory2d import Config, load_aircraft_profile
from swarm_sim.trajectory2d.dynamics import G


MODELS = ("c172p", "x8")
SHAPES = ("straight", "gentle_bend")
WIND_CASES = ("calm", "steady_east", "headwind", "lateral_gust")
DURATION_S = 30.0
STEP_S = 0.02
GATE_S = 25.0
GATE_TIME_TOLERANCE_S = 1.0
GATE_RADIUS_M = 10.0
POSITION_LIMIT_M = 10.0
LATERAL_LIMIT_M = 10.0
TAIL_S = 5.0
TAIL_LATERAL_LIMIT_M = 1.0
CLOCK_TOLERANCE_S = 1e-8
WIND_TOLERANCE_M_S = 1e-6


@dataclass(frozen=True)
class SampledEnvelope:
    profile_sha256: str
    min_airspeed_m_s: float
    max_airspeed_m_s: float
    max_bank_deg: float
    max_flight_path_deg: float
    max_roll_rate_deg_s: float
    max_flight_path_rate_deg_s: float
    max_climb_rate_m_s: float
    max_descent_rate_m_s: float
    max_vertical_acceleration_m_s2: float
    max_thrust_acceleration_m_s2: float
    min_load_factor: float
    max_load_factor: float
    stall_speed_with_margin_m_s: float


def model_envelope(model):
    profile = load_aircraft_profile(replay.PROFILE_DIR / replay.MODELS[model][1])
    config = profile.apply(Config())
    return SampledEnvelope(
        profile.sha256,
        config.limits.min_speed,
        config.limits.max_speed,
        config.limits.max_bank_deg,
        config.flight.max_flight_path_deg,
        config.limits.max_roll_rate_deg_s,
        config.flight.max_flight_path_rate_deg_s,
        config.max_climb_rate,
        config.descent_rate_limit,
        config.max_vertical_acceleration,
        config.flight.max_thrust_acceleration,
        config.flight.min_load_factor,
        config.flight.max_load_factor,
        config.flight.stall_speed * config.flight.stall_margin,
    )


def campaign_limits(envelopes):
    return {
        "duration_s": DURATION_S,
        "sample_step_s": STEP_S,
        "clock_tolerance_s": CLOCK_TOLERANCE_S,
        "scheduled_gate_s": GATE_S,
        "gate_time_tolerance_s": GATE_TIME_TOLERANCE_S,
        "gate_radius_m": GATE_RADIUS_M,
        "maximum_timed_position_error_m": POSITION_LIMIT_M,
        "maximum_lateral_error_m": LATERAL_LIMIT_M,
        "final_interval_s": TAIL_S,
        "maximum_final_interval_lateral_error_m": TAIL_LATERAL_LIMIT_M,
        "wind_component_tolerance_m_s": WIND_TOLERANCE_M_S,
        "wind_schedule": {
            "steady_ramp_duration_s": 5.0,
            "steady_east_ned_m_s": [0, 2, 0],
            "headwind_ned_m_s": [-2, 0, 0],
            "gust_peak_east_m_s": 2.0,
            "gust_interval_s": [10.0, 15.0],
            "convention": ("Calm trim at t=0. Each later command applies before the step ending at its timestamp "
                           "and is read back after the step."),
        },
        "sampled_envelopes": {model: asdict(bounds) for model, bounds in envelopes.items()},
    }


def expected_wind(case, times):
    """Compute the predeclared wind schedule without consulting the replay."""
    wind = np.zeros((len(times), 3))
    ramp = 1 - np.cos(np.pi * np.clip(times / 5.0, 0, 1))
    if case == "steady_east":
        wind[:, 1] = ramp
    elif case == "headwind":
        wind[:, 0] = -ramp
    elif case == "lateral_gust":
        gust = (times >= 10.0) & (times <= 15.0)
        wind[gust, 1] = 1 - np.cos(2 * np.pi * (times[gust] - 10.0) / 5.0)
    elif case != "calm":
        raise ValueError(f"unknown wind case {case}")
    return wind


def numeric_array(values, shape, label):
    data = np.asarray(values, dtype=float)
    if data.shape != shape or not np.all(np.isfinite(data)):
        raise ValueError(f"{label} must be finite with shape {shape}")
    return data


def reference_geometry(reference, clock):
    times = np.asarray(reference["time_s"], dtype=float)
    if (times.ndim != 1 or times.size < 2 or not np.all(np.isfinite(times))
            or times[0] != 0 or times[-1] != DURATION_S or np.any(np.diff(times) <= 0)):
        raise ValueError("reference clock must increase from 0 to 30 s")
    positions = numeric_array(reference["position_neu_m"], (times.size, 3), "reference positions")
    segments = np.diff(positions, axis=0)
    horizontal_lengths = np.linalg.norm(segments[:, :2], axis=1)
    if np.any(horizontal_lengths <= 0):
        raise ValueError("reference must have a horizontal tangent on each segment")
    synchronized = np.column_stack([np.interp(clock, times, axis) for axis in positions.T])
    indices = np.clip(np.searchsorted(times, clock, side="right") - 1, 0, len(segments) - 1)
    lateral_ne = np.column_stack((-segments[:, 1], segments[:, 0])) / horizontal_lengths[:, None]
    center = np.array([np.interp(GATE_S, times, axis) for axis in positions.T])
    # Use the incoming tangent of the prefix ending at the scheduled gate.
    incoming = segments[np.searchsorted(times, GATE_S, side="left") - 1]
    return synchronized, lateral_ne[indices], center, incoming / np.linalg.norm(incoming)


def first_forward_crossing(clock, positions, center, normal):
    signed_distance = (positions - center) @ normal
    nonzero = np.flatnonzero(signed_distance)
    brackets = np.flatnonzero(
        (signed_distance[nonzero[:-1]] < 0) & (signed_distance[nonzero[1:]] > 0)
    )
    if not brackets.size:
        return None
    left = nonzero[brackets[0]]
    right = left + 1
    fraction = -signed_distance[left] / (signed_distance[right] - signed_distance[left])
    time = clock[left] + fraction * (clock[right] - clock[left])
    position = positions[left] + fraction * (positions[right] - positions[left])
    return {
        "time_s": float(time),
        "time_offset_s": float(time - GATE_S),
        "position_neu_m": position.tolist(),
        "radial_error_m": float(np.linalg.norm(position - center)),
    }


def sampled_envelope(sample_column, clock, envelope):
    def series(key):
        return sample_column(key, clock.shape)

    steps = np.diff(clock)
    speed = series("actual_airspeed_m_s")
    bank = series("actual_bank_deg")
    lift = series("actual_lift_over_weight")
    vertical = series("actual_vertical_speed_m_s")
    vertical += sample_column("observed_wind_ned_m_s", (clock.size, 3))[:, 2]
    gamma = np.full(clock.shape, np.nan)
    valid = (speed > 0.0) & (np.abs(vertical) <= speed)
    gamma[valid] = np.degrees(np.arcsin(vertical[valid] / speed[valid]))
    stall_ceiling = np.minimum(envelope.max_load_factor, (speed / envelope.stall_speed_with_margin_m_s) ** 2)
    return {
        "airspeed_m_s": (speed, envelope.min_airspeed_m_s, envelope.max_airspeed_m_s),
        "bank_deg": (bank, -envelope.max_bank_deg, envelope.max_bank_deg),
        "bank_rate_deg_s": (np.diff(bank) / steps, -envelope.max_roll_rate_deg_s, envelope.max_roll_rate_deg_s),
        "air_flight_path_deg": (gamma, -envelope.max_flight_path_deg, envelope.max_flight_path_deg),
        "air_flight_path_rate_deg_s": (
            np.diff(gamma) / steps, -envelope.max_flight_path_rate_deg_s, envelope.max_flight_path_rate_deg_s
        ),
        "air_vertical_speed_m_s": (vertical, -envelope.max_descent_rate_m_s, envelope.max_climb_rate_m_s),
        "air_vertical_acceleration_m_s2": (
            np.diff(vertical) / steps, -envelope.max_vertical_acceleration_m_s2, envelope.max_vertical_acceleration_m_s2
        ),
        "thrust_acceleration_m_s2": (G * series("actual_thrust_over_weight"), 0., envelope.max_thrust_acceleration_m_s2),
        "lift_over_weight": (lift, envelope.min_load_factor, envelope.max_load_factor),
        "loaded_stall_margin": (stall_ceiling - lift, 0., np.inf),
    }


def score_trace(trace, wind_case, envelope):
    """Score the raw own-state measurements and separate timed reference."""
    groups = ("technical", "wind", "timing", "tracking", "envelope")
    failures = {group: [] for group in groups}
    metrics = {}
    gate = None
    grid = np.arange(round(DURATION_S / STEP_S) + 1) * STEP_S

    def sample_column(key, shape):
        return numeric_array([sample[key] for sample in trace["samples"]], shape, key)

    clock = None
    try:
        candidate = sample_column("time_s", grid.shape)
        if not np.allclose(candidate, grid, rtol=0.0, atol=CLOCK_TOLERANCE_S):
            raise ValueError("sample clock does not match the full elapsed 50 Hz grid")
        clock = candidate
    except (KeyError, TypeError, ValueError, OverflowError) as exc:
        failures["technical"].append(f"sample_clock_invalid: {exc}")

    try:
        commanded = sample_column("commanded_wind_ned_m_s", (grid.size, 3))
        observed = sample_column("observed_wind_ned_m_s", (grid.size, 3))
        expected = expected_wind(wind_case, grid)
        metrics["max_wind_command_error_m_s"] = float(np.max(np.abs(commanded - expected)))
        metrics["max_wind_readback_error_m_s"] = float(np.max(np.abs(observed - expected)))
        metrics["max_wind_command_readback_difference_m_s"] = float(np.max(np.abs(commanded - observed)))
        for key in ("max_wind_command_error_m_s", "max_wind_readback_error_m_s",
                    "max_wind_command_readback_difference_m_s"):
            if metrics[key] > WIND_TOLERANCE_M_S:
                failures["wind"].append(key)
    except (KeyError, TypeError, ValueError, OverflowError) as exc:
        failures["wind"].append(f"wind_evidence_invalid: {exc}")

    if clock is not None:
        try:
            for key, (values, lower, upper) in sampled_envelope(sample_column, clock, envelope).items():
                finite = np.isfinite(values)
                violations = ~finite | (values < lower) | (values > upper)
                metrics[key] = {
                    "min": float(values[finite].min()) if finite.any() else None,
                    "max": float(values[finite].max()) if finite.any() else None,
                    "violating_samples": int(violations.sum()),
                }
                if violations.any():
                    failures["envelope"].append(key)
        except (KeyError, TypeError, ValueError, OverflowError) as exc:
            failures["technical"].append(f"envelope_evidence_invalid: {exc}")

    if clock is not None:
        try:
            positions = sample_column("actual_position_neu_m", (grid.size, 3))
            reference, lateral_ne, center, normal = reference_geometry(trace["reference"], clock)
            error = positions - reference
            lateral = np.abs(np.sum(error[:, :2] * lateral_ne, axis=1))
            metrics["max_timed_position_error_m"] = float(np.linalg.norm(error, axis=1).max())
            metrics["max_lateral_error_m"] = float(lateral.max())
            metrics["max_final_interval_lateral_error_m"] = float(lateral[grid >= DURATION_S - TAIL_S].max())
            for key, limit in (
                ("max_timed_position_error_m", POSITION_LIMIT_M),
                ("max_lateral_error_m", LATERAL_LIMIT_M),
                ("max_final_interval_lateral_error_m", TAIL_LATERAL_LIMIT_M),
            ):
                if metrics[key] > limit:
                    failures["tracking"].append(key)

            gate = {"center_neu_m": center.tolist(), "normal_neu": normal.tolist(),
                    "crossing": first_forward_crossing(clock, positions, center, normal)}
            crossing = gate["crossing"]
            if crossing is None:
                failures["timing"].append("missing_forward_crossing")
            else:
                if crossing["time_offset_s"] < -GATE_TIME_TOLERANCE_S - CLOCK_TOLERANCE_S:
                    failures["timing"].append("premature_crossing")
                if crossing["time_offset_s"] > GATE_TIME_TOLERANCE_S + CLOCK_TOLERANCE_S:
                    failures["timing"].append("late_crossing")
                if crossing["radial_error_m"] > GATE_RADIUS_M:
                    failures["timing"].append("off_gate_crossing")
        except (KeyError, TypeError, ValueError, OverflowError) as exc:
            failures["technical"].append(f"position_or_reference_invalid: {exc}")

    return {"passed": not any(failures.values()), "failures": failures, "metrics": metrics, "gate": gate}


def json_value(value):
    """Keep malformed numeric evidence serializable, with invalid values as null."""
    if isinstance(value, np.ndarray):
        return json_value(value.tolist())
    if isinstance(value, np.generic):
        return json_value(value.item())
    if isinstance(value, dict):
        return {key: json_value(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [json_value(item) for item in value]
    if isinstance(value, float) and not np.isfinite(value):
        return None
    return value


def write_json(path, data):
    encoded = json.dumps(json_value(data), allow_nan=False, separators=(",", ":"))
    with path.open("x", encoding="utf-8") as stream:
        stream.write(encoded + "\n")


def run_campaign(output_dir, *, x8_root):
    envelopes = {model: model_envelope(model) for model in MODELS}
    limits = campaign_limits(envelopes)
    output_dir.mkdir(parents=True, exist_ok=False)
    evidence_dir = output_dir / "evidence"
    evidence_dir.mkdir()
    write_json(output_dir / "limits.json", limits)
    rows = []
    for model, shape, wind_case in product(MODELS, SHAPES, WIND_CASES):
        case = {"model": model, "shape": shape, "wind_case": wind_case}
        evidence = f"evidence/{model}-{shape}-{wind_case}.json"
        trace = None
        try:
            trace = replay.run_qualification_trace(model, shape, wind_case, x8_root=x8_root)
            result = score_trace(trace, wind_case, envelopes[model])
        except Exception as exc:
            result = {"passed": False, "failures": {"technical": [f"{type(exc).__name__}: {exc}"]},
                      "metrics": {}, "gate": None}
        row = {**case, **result, "evidence": evidence}
        write_json(output_dir / evidence, {"case": case, "result": result, "trace": trace})
        rows.append(row)

    passed = sum(row["passed"] for row in rows)
    summary = {
        "schema": "swarmtraj-jsbsim-transect-qualification-v1",
        "limits": "limits.json",
        "case_count": len(rows),
        "passed_count": passed,
        "failed_count": len(rows) - passed,
        "passed": passed == len(rows),
        "cases": rows,
    }
    write_json(output_dir / "summary.json", summary)
    return summary


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", required=True, type=Path, help="new directory for qualification evidence")
    parser.add_argument("--x8-root", default=replay.DEFAULT_ROOT, type=Path, help="local pinned X8 model cache")
    args = parser.parse_args(argv)
    try:
        summary = run_campaign(args.output_dir, x8_root=args.x8_root)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    print(f"{summary['passed_count']}/{summary['case_count']} cases passed. {args.output_dir / 'summary.json'}")
    return 0 if summary["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
