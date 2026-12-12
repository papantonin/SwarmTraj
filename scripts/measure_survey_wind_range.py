"""Measure a fixed civilian survey replay over predeclared signed wind discrepancies."""

import argparse
import gzip
from hashlib import sha256
import json
from pathlib import Path
import sys

from qualify_survey_references import (
    EXPECTED_FORECAST_NE_M_S,
    MIN_OBSTACLE_CLEARANCE_M,
    OBSTACLE_ECEF_M,
    OBSTACLE_RADIUS_M,
    REPLAY_LIMITS,
    REQUIRED_ENVELOPE_CHECKS,
    TIME_S,
    WIND_READBACK_TOLERANCE_M_S,
    check_replay,
)
from replay_survey_reference import WindCase, replay
from swarm_sim.trajectory2d.survey_reference import load_survey_reference


MAGNITUDES_M_S = (0.25, 0.5, 1., 1.5, 2.)
MODES = ("baseline", "local-wind")
DIRECTIONS = (
    ("headwind", -1., 0.),
    ("tailwind", 1., 0.),
    ("less-eastward", 0., -1.),
    ("more-eastward", 0., 1.),
)
PEAK_METRICS = (
    "initial_position_error_m",
    "max_timed_position_error_m",
    "max_abs_along_track_error_m",
    "max_abs_lateral_error_m",
    "max_abs_local_timing_error_s",
    "peak_sampled_ground_speed_m_s",
    "peak_wind_readback_component_error_m_s",
)


def matrix():
    north, east = EXPECTED_FORECAST_NE_M_S
    return (("nominal", 0., WindCase(north, east)), *(
        (direction, magnitude, WindCase(north + dn * magnitude, east + de * magnitude))
        for direction, dn, de in DIRECTIONS
        for magnitude in MAGNITUDES_M_S
    ))


def summarize(rows):
    """Find the first observed physical rejection and retain unavailable samples."""
    directions = {}
    for direction, _, _ in DIRECTIONS:
        samples = [row for row in rows if row["direction"] == direction]
        failures = [row["magnitude_m_s"] for row in samples if row["status"] == "failed"]
        missing = [row["magnitude_m_s"] for row in samples if row["status"] == "technical_failure"]
        directions[direction] = {
            "first_tested_failure_m_s": min(failures, default=None),
            "passing_samples_m_s": [
                row["magnitude_m_s"] for row in samples if row["status"] == "passed"
            ],
            "missing_samples_m_s": missing,
        }
    return directions


def diagnostics(evidence):
    return [
        {
            "aircraft_id": row["aircraft_id"],
            "model": row["model"],
            "jsbsim": row["jsbsim"],
            **{metric: row[metric] for metric in PEAK_METRICS},
            "peak_wind_estimate_error_m_s": row["peak_wind_estimate_error_m_s"],
            "control_step_counts": row["control_step_counts"],
            "final_signed_along_track_error_m": row["signed_along_track_error_m"][-1],
            "final_signed_lateral_error_m": row["signed_lateral_error_m"][-1],
            "final_local_timing_error_s": row["local_timing_error_s"][-1],
        }
        for row in evidence["aircraft"]
    ]


def measure(plan_path, output, modes):
    original = plan_path.read_bytes()
    digest = sha256(original).hexdigest()
    plan = load_survey_reference(plan_path)
    if plan["shape"] != "straight" or tuple(
        plan["wind_forecast"]["velocity_xy_mps"]
    ) != EXPECTED_FORECAST_NE_M_S:
        raise ValueError("campaign requires a straight survey with the nominal N=0 E=2 m/s forecast")
    if plan_path.read_bytes() != original:
        raise ValueError("survey reference changed while loading")

    output.mkdir(parents=True, exist_ok=False)
    cases = matrix()
    report = {
        "schema": "swarmtraj-civilian-survey-wind-range-v1",
        "plan_path": str(plan_path),
        "plan_sha256": digest,
        "reference_sha256": plan["sha256"],
        "forecast_ne_m_s": EXPECTED_FORECAST_NE_M_S,
        "horizon_s": float(TIME_S[-1]),
        "sample_count": TIME_S.size,
        "simulation": "Two independently initialized stock JSBSim C172P instances per replay.",
        "limits": {
            **REPLAY_LIMITS,
            "min_obstacle_clearance_m": MIN_OBSTACLE_CLEARANCE_M,
            "wind_readback_component_tolerance_m_s": WIND_READBACK_TOLERANCE_M_S,
        },
        "required_envelope_checks": sorted(REQUIRED_ENVELOPE_CHECKS),
        "obstacle": {"center_ecef_m": OBSTACLE_ECEF_M, "radius_m": OBSTACLE_RADIUS_M},
        "matrix": [
            {"direction": direction, "magnitude_m_s": magnitude,
             "actual_wind_ne_m_s": [wind.north_m_s, wind.east_m_s]}
            for direction, magnitude, wind in cases
        ],
        "modes": {},
    }
    for mode in modes:
        local_wind = mode == "local-wind"
        rows = []
        for case, (_, magnitude, wind) in zip(report["matrix"], cases, strict=True):
            row = {**case, "status": "technical_failure"}
            rows.append(row)
            try:
                if plan_path.read_bytes() != original:
                    raise ValueError("frozen survey reference changed before replay")
                evidence = replay(plan_path, wind, local_wind=local_wind)
                row.update(replay_status=evidence["status"],
                           replay_plan_sha256=evidence.get("plan_sha256"))
                raw = json.dumps(evidence, allow_nan=False, separators=(",", ":")).encode()
                name = f"{mode}-{case['direction']}-{magnitude:g}.json.gz"
                (output / name).write_bytes(gzip.compress(raw, compresslevel=3, mtime=0))
                row["replay_evidence"] = name
                if plan_path.read_bytes() != original:
                    raise ValueError("frozen survey reference changed during replay")
                if evidence.get("local_wind") is not local_wind:
                    raise ValueError("replay mode differs from the requested controller mode")
                failures, obstacles = check_replay(evidence, digest, plan, wind, local_wind=local_wind)
                separation = {
                    key: value for key, value in evidence["separation"].items()
                    if key not in {"sampled_distance_m", "interval_lower_bounds_m"}
                }
                row.update(
                    diagnostics=diagnostics(evidence),
                    failures=failures,
                    obstacle_clearance=obstacles,
                    separation=separation,
                    status="failed" if failures else "passed",
                )
            except (OSError, ValueError, TypeError, KeyError, IndexError, RuntimeError) as exc:
                row["error"] = f"{type(exc).__name__}: {exc}"

        report["modes"][mode] = {
            "samples": rows,
            "directions": summarize(rows),
            "missing_cases": [
                {"direction": row["direction"], "magnitude_m_s": row["magnitude_m_s"]}
                for row in rows if row["status"] == "technical_failure"
            ],
        }
    (output / "summary.json").write_text(
        json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8",
    )
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True, help="New evidence directory")
    parser.add_argument("--mode", choices=(*MODES, "both"), default="both")
    args = parser.parse_args(argv)
    try:
        report = measure(args.plan, args.output, MODES if args.mode == "both" else (args.mode,))
    except (OSError, ValueError, RuntimeError) as exc:
        print(f"Could not complete survey wind measurement: {exc}", file=sys.stderr)
        return 2
    return 2 if any(mode["missing_cases"] for mode in report["modes"].values()) else 0


if __name__ == "__main__":
    raise SystemExit(main())
