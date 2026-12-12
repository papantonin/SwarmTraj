"""Compare the existing X8 controller's wind switch on one straight survey."""

import argparse
import math
from pathlib import Path

from qualify_trajectory_controller import (
    CLOCK_TOLERANCE_S,
    GATE_S,
    POSITION_LIMIT_M,
    campaign_limits,
    model_envelope,
    score_trace,
    write_json,
)
from replay_trajectory_controller import DEFAULT_ROOT, run_qualification_trace


def diagnose_trace(trace, max_airspeed_m_s):
    """Compare timed position and speed demand with achieved own-aircraft motion."""
    if trace["model"] != "x8" or trace["shape"] != "straight":
        raise ValueError("diagnosis requires the straight northbound X8 transect")
    points = []
    preceding = []
    for sample in trace["samples"]:
        north, east, up = (
            actual - desired for actual, desired in zip(
                sample["actual_position_neu_m"], sample["reference_position_neu_m"], strict=True
            )
        )
        desired_ground = sample["reference_ground_speed_m_s"]
        wind_north, wind_east, wind_down = sample["observed_wind_ned_m_s"]
        required_air = math.hypot(desired_ground - wind_north, wind_east, wind_down)
        control = sample["preceding_control"]
        point = {
            "time_s": sample["time_s"],
            "longitudinal_error_m": north,
            "lateral_error_m": east,
            "vertical_error_m": up,
            "position_error_m": math.hypot(north, east, up),
            "reference_ground_speed_m_s": desired_ground,
            "measured_ground_speed_m_s": sample["actual_ground_speed_m_s"],
            "measured_north_ground_speed_m_s": sample["actual_ground_velocity_ned_m_s"][0],
            "measured_airspeed_m_s": sample["actual_airspeed_m_s"],
            "airspeed_required_for_reference_ground_velocity_m_s": required_air,
            "applied_jsbsim_throttle_command_norm": sample["actual_throttle_norm"],
            "preceding_control": control,
        }
        points.append(point)
        if control is not None and point["time_s"] <= GATE_S + CLOCK_TOLERANCE_S:
            preceding.append(point)

    steady = [point for point in preceding if point["time_s"] >= 5. - CLOCK_TOLERANCE_S]
    controls = [point["preceding_control"] for point in preceding]
    peak_demand = max(preceding, key=lambda point: point["preceding_control"]["requested_airspeed_m_s"])
    demand = peak_demand["preceding_control"]["requested_airspeed_m_s"]
    measured_max = max(point["measured_airspeed_m_s"] for point in steady)
    first_reference_speed = next((
        point for point in steady
        if point["measured_airspeed_m_s"] >= point["airspeed_required_for_reference_ground_velocity_m_s"]
    ), None)
    return {
        "first_over_position_limit": next(
            (point for point in points if point["position_error_m"] > POSITION_LIMIT_M), None
        ),
        "peak_position_error": max(points, key=lambda point: point["position_error_m"]),
        "through_scheduled_gate": {
            "time_s": GATE_S,
            "profile_max_airspeed_m_s": max_airspeed_m_s,
            "maximum_requested_airspeed_m_s": demand,
            "peak_airspeed_demand_sample": peak_demand,
            "maximum_applied_airspeed_setpoint_m_s": max(
                command["applied_airspeed_setpoint_m_s"] for command in controls
            ),
            "airspeed_demand_exceeded_profile": demand > max_airspeed_m_s,
            "airspeed_setpoint_clipped_steps": sum(
                command["requested_airspeed_m_s"] != command["applied_airspeed_setpoint_m_s"]
                for command in controls
            ),
            "upper_throttle_clipped_steps": sum(
                command["throttle_clipped"] and command["applied_throttle"] >= command["throttle_limit"]
                for command in controls
            ),
            "maximum_applied_throttle": max(command["applied_throttle"] for command in controls),
            "peak_requested_airspeed_reached": max(
                point["measured_airspeed_m_s"] for point in preceding
            ) >= demand,
            "post_ramp_maximum_measured_airspeed_m_s": measured_max,
            "post_ramp_maximum_measured_north_ground_speed_m_s": max(
                point["measured_north_ground_speed_m_s"] for point in steady
            ),
            "first_post_ramp_sample_reaching_reference_airspeed": first_reference_speed,
        },
    }


def matched_pair(off, on):
    """Verify the frozen inputs and trim before interpreting switch outcomes."""
    def stock_settings(trace):
        settings = dict(trace["controller"]["settings"])
        del settings["wind_compensation"]
        return settings

    return {
        "reference": off["reference"] == on["reference"],
        "model_assets_and_profile": all(
            off[key] == on[key] for key in ("model_assets_sha256", "profile", "jsbsim_version")
        ),
        "initial_sample": off["samples"][0] == on["samples"][0],
        "conditions": off["conditions"] == on["conditions"],
        "trim_and_controller_settings": (
            stock_settings(off) == stock_settings(on)
            and off["controller"]["trim_commands"] == on["controller"]["trim_commands"]
        ),
        "commanded_and_observed_wind": all(
            a[key] == b[key]
            for a, b in zip(off["samples"], on["samples"], strict=True)
            for key in ("commanded_wind_ned_m_s", "observed_wind_ned_m_s")
        ),
    }


def run_comparison(output_dir, *, x8_root=DEFAULT_ROOT):
    envelope = model_envelope("x8")
    output_dir.mkdir(parents=True, exist_ok=False)
    summary = {
        "schema": "swarmtraj-jsbsim-x8-survey-headwind-ab-v1",
        "limits": campaign_limits({"x8": envelope}),
        "cases": {},
    }
    for wind in ("calm", "headwind"):
        pair = {}
        traces = []
        for enabled in (False, True):
            mode = "on" if enabled else "off"
            trace = run_qualification_trace("x8", "straight", wind, x8_root=x8_root,
                                            wind_compensation=enabled)
            traces.append(trace)
            file = f"x8-straight-{wind}-{mode}.json"
            pair[mode] = {
                "trace": file,
                "trajectory_sha256": trace["reference"]["trajectory_sha256"],
                "qualification": score_trace(trace, wind, envelope),
                "diagnosis": diagnose_trace(trace, envelope.max_airspeed_m_s),
            }
            write_json(output_dir / file, trace)
        pair["same_inputs"] = matched_pair(*traces)
        summary["cases"][wind] = pair
    summary["paired_inputs_verified"] = all(all(pair["same_inputs"].values()) for pair in summary["cases"].values())
    summary["all_trials_qualified"] = all(
        pair[mode]["qualification"]["passed"] for pair in summary["cases"].values() for mode in ("off", "on")
    )
    write_json(output_dir / "summary.json", summary)
    return summary


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--x8-root", type=Path, default=DEFAULT_ROOT)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args(argv)
    summary = run_comparison(args.output_dir, x8_root=args.x8_root)
    for wind, pair in summary["cases"].items():
        for mode in ("off", "on"):
            result = pair[mode]["qualification"]
            peak = result["metrics"]["max_timed_position_error_m"]
            print(f"{wind} wind compensation {mode}: {peak:.3f} m peak, "
                  f"{'passed' if result['passed'] else 'failed'}")
    return 0 if summary["paired_inputs_verified"] and summary["all_trials_qualified"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
