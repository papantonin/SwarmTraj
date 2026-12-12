"""Compare physical C172P tracking with calm and frozen-wind heading references."""

import argparse
from dataclasses import asdict
from hashlib import sha256
from importlib.metadata import version
import json
import math
from pathlib import Path
import shutil
import sys
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import numpy as np

from jsbsim_aircraft_bindings import fingerprint_model
from swarm_sim.trajectory2d.aircraft_profiles import load_aircraft_profile
from swarm_sim.trajectory2d.flight3d import G
from swarm_sim.trajectory2d.wind_forecast import load_wind_forecast
from validate_jsbsim_maneuvers import AIRCRAFT, METRES_PER_FOOT, Maneuver, initialize, measure, trim


DT_S = 0.01
DURATION_S = 30.
TIME_S = np.arange(round(DURATION_S / DT_S) + 1) * DT_S
INJECTED_NED_M_S = (0., 2., 0.)
AXES = ("north", "east", "down")
REQUEST = Maneuver()
REPO = Path(__file__).resolve().parents[1]
BINDINGS = REPO / "examples/scenarios/jsbsim_c172_mix_bindings.json"
PROFILE_PATH = REPO / "examples/aircraft/c172p_jsbsim_approx.json"
AUTOPILOT_FILE = "aircraft/c172x/c172ap.xml"
AUTOPILOT_SHA256 = "1e83fec37beabf33e1a1bdd7a30fb5d4aeca79ddb52a2dca58a7bcfc1d20e570"


def stage_airframe(stock_root, staged_root, model_assets):
    """Wire the stock C172X autopilot to the stock C172P control sums."""
    for filename in model_assets:
        destination = staged_root / filename
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(stock_root / filename, destination)
    aircraft_dir = staged_root / "aircraft" / AIRCRAFT
    autopilot = (stock_root / AUTOPILOT_FILE).read_bytes()
    if sha256(autopilot).hexdigest() != AUTOPILOT_SHA256:
        raise ValueError("stock C172 autopilot asset hash mismatch")
    (aircraft_dir / "c172ap.xml").write_bytes(autopilot)
    model_path = aircraft_dir / f"{AIRCRAFT}.xml"
    model = ET.parse(model_path)
    root = model.getroot()
    controls = root.find("flight_control")
    root.insert(list(root).index(controls), ET.Element("autopilot", file="c172ap"))
    for channel, command in (("Pitch", "elevator"), ("Roll", "aileron")):
        summer = controls.find(f"./channel[@name='{channel}']/summer")
        ET.SubElement(summer, "input").text = f"ap/{command}_cmd"
    model.write(model_path, encoding="utf-8")
    return sha256(model_path.read_bytes()).hexdigest()


def load_tracking_fixture(jsbsim):
    model_version = version("jsbsim")
    if model_version != "1.3.3":
        raise ValueError(f"stock model provenance requires JSBSim 1.3.3, found {model_version}")
    stock_root = Path(jsbsim.get_default_root_dir())
    bindings = json.loads(BINDINGS.read_text(encoding="utf-8"))["aircraft"]
    binding = next((row for row in bindings if row["model"] == AIRCRAFT), None)
    if binding is None:
        raise ValueError("pinned C172P model binding is missing")
    assets = fingerprint_model(stock_root, AIRCRAFT, binding["assets"])
    profile = load_aircraft_profile(PROFILE_PATH)
    if profile.sha256 != binding["profile_sha256"]:
        raise ValueError("C172P bench profile fingerprint mismatch")
    return stock_root, profile, {
        "aircraft": AIRCRAFT, "version": model_version, "model_sha256": assets,
        "aircraft_profile_sha256": profile.sha256,
        "autopilot_sha256": {AUTOPILOT_FILE: AUTOPILOT_SHA256},
    }


def observe(fdm, start_time):
    return {
        **measure(fdm),
        "time_s": fdm["simulation/sim-time-sec"] - start_time,
        "heading_deg": fdm["attitude/psi-deg"],
        "pitch_deg": fdm["attitude/theta-deg"],
        "earth_fixed_position_xyz_m": [
            fdm[f"position/ecef-{axis}-ft"] * METRES_PER_FOOT for axis in "xyz"
        ],
        "ground_velocity_ned_m_s": [
            fdm[f"velocities/v-{axis}-fps"] * METRES_PER_FOOT for axis in AXES
        ],
        "wind_readback_ned_m_s": [
            fdm[f"atmosphere/total-wind-{axis}-fps"] * METRES_PER_FOOT for axis in AXES
        ],
        "autopilot_aileron_command_norm": fdm["ap/aileron_cmd"],
        "autopilot_elevator_command_norm": fdm["ap/elevator_cmd"],
    }


def run_tracking(jsbsim, root, heading_deg, *, initial_heading_deg=0., longitude_deg=0.,
                 wind_ned_m_s=INJECTED_NED_M_S, initialize_ap_references=False,
                 engage_ap=True, dt=DT_S):
    fdm = initialize(jsbsim, root, REQUEST, dt=dt, heading_deg=initial_heading_deg,
                     longitude_deg=longitude_deg)
    if initialize_ap_references:
        # Feed the intended references through the stock filters during trim
        # and IC evaluation, with hold switches still off and no time advance.
        fdm["ap/altitude_setpoint"] = fdm["position/h-agl-ft"]
        fdm["ap/heading_setpoint"] = heading_deg
    _, converged = trim(jsbsim, fdm, REQUEST)
    if not converged:
        raise RuntimeError("JSBSim calm trim did not converge")
    axes = ("phi", "theta", "psi")
    attitude = [fdm[f"attitude/{axis}-deg"] for axis in axes]
    ground_velocity = [fdm[f"velocities/v-{axis}-fps"] for axis in AXES]
    trim_throttle = fdm["fcs/throttle-cmd-norm"]
    # Initialize in the moving airmass while preserving the calm-trim air state.
    north, east, _ = wind_ned_m_s
    fdm["ic/vw-mag-fps"] = math.hypot(north, east) / METRES_PER_FOOT
    fdm["ic/vw-dir-deg"] = math.degrees(math.atan2(east, north)) % 360.
    for axis, value in zip(("phi", "theta", "psi-true"), attitude, strict=True):
        fdm[f"ic/{axis}-deg"] = value
    for axis, value, wind in zip("ned", ground_velocity, wind_ned_m_s, strict=True):
        fdm[f"ic/v{axis}-fps"] = value + wind / METRES_PER_FOOT
    if not fdm.run_ic():
        raise RuntimeError("JSBSim constant-wind initialization failed")
    fdm["fcs/throttle-cmd-norm"] = trim_throttle
    start_time = fdm["simulation/sim-time-sec"]
    samples = [observe(fdm, start_time)]
    if abs(samples[0]["airspeed_m_s"] - REQUEST.airspeed_m_s) > 0.25:
        raise RuntimeError("JSBSim wind initialization did not preserve the trim airspeed")
    if not initialize_ap_references:
        fdm["ap/altitude_setpoint"] = REQUEST.altitude_m / METRES_PER_FOOT
    fdm["ap/heading_setpoint"] = heading_deg
    fdm["ap/heading_hold"] = float(engage_ap)
    fdm["ap/altitude_hold"] = float(engage_ap)
    for _ in range(round(DURATION_S / dt)):
        if not fdm.run():
            raise RuntimeError("JSBSim stopped before the end of the tracking window")
        samples.append(observe(fdm, start_time))
    return {key: np.asarray([row[key] for row in samples]) for key in samples[0]}


def score(trace, profile, *, heading_deg=0., longitude_deg=0.,
          wind_ned_m_s=INJECTED_NED_M_S):
    if not all(np.isfinite(values).all() for values in trace.values()):
        raise RuntimeError("nonfinite JSBSim flight measurements")
    if not np.allclose(trace["time_s"], TIME_S, rtol=0., atol=1e-7):
        raise RuntimeError("JSBSim simulation clock did not cover the expected sample times")
    wind_error = float(np.max(np.abs(trace["wind_readback_ned_m_s"] - wind_ned_m_s)))
    if wind_error > 1e-9:
        raise RuntimeError(f"JSBSim wind read-back mismatch ({wind_error:g} m/s)")
    ecef = trace["earth_fixed_position_xyz_m"]
    longitude = math.radians(longitude_deg)
    east = np.array([-math.sin(longitude), math.cos(longitude), 0.])
    delta = ecef - ecef[0]
    ne = np.column_stack((delta[:, 2], delta @ east))
    altitude = trace["altitude_m"]
    heading = math.radians(heading_deg)
    across = ne @ [-math.sin(heading), math.cos(heading)]
    absolute = np.abs(across)
    speed = trace["airspeed_m_s"]
    bank = trace["bank_deg"]
    load = trace["lift_over_weight"]
    vertical = -trace["ground_velocity_ned_m_s"][:, 2]
    slope = np.degrees(np.arctan2(vertical, np.sqrt(np.maximum(0., speed**2 - vertical**2))))
    peak_vertical_acceleration = float(np.max(np.abs(np.diff(vertical))) / DT_S)
    limits, flight, performance = profile.limits, profile.flight, profile.performance
    checks = {
        "airspeed": (limits.min_speed <= speed).all() and (speed <= limits.max_speed).all(),
        "bank": np.max(np.abs(bank)) <= limits.max_bank_deg,
        "bank_rate": np.max(np.abs(np.diff(bank))) / DT_S <= limits.max_roll_rate_deg_s,
        "flight_path": np.max(np.abs(slope)) <= flight.max_flight_path_deg,
        "flight_path_rate": np.max(np.abs(np.diff(slope))) / DT_S <= flight.max_flight_path_rate_deg_s,
        "vertical_speed": (vertical >= -performance.max_descent_rate).all()
        and (vertical <= performance.max_climb_rate).all(),
        "vertical_acceleration": peak_vertical_acceleration <= performance.max_vertical_acceleration,
        "load": ((load >= flight.min_load_factor) & (load <= flight.max_load_factor)).all(),
        "stall_margin": (load <= flight.load_ceiling(speed)).all(),
        "thrust_acceleration": np.max(trace["thrust_over_weight"]) * G <= flight.max_thrust_acceleration,
    }
    return {
        "status": "completed",
        "sampled_envelope_passed": bool(all(checks.values())),
        "sampled_envelope_checks": {name: bool(value) for name, value in checks.items()},
        "cross_track": {
            "rms_m": float(np.sqrt(np.mean(across**2))),
            "p95_absolute_m": float(np.quantile(absolute, .95)),
            "peak_absolute_m": float(np.max(absolute)),
            "peak_time_s": float(trace["time_s"][np.argmax(absolute)]),
            "final_signed_m": float(across[-1]),
        },
        "sampled_airspeed_range_m_s": [float(np.min(speed)), float(np.max(speed))],
        "sampled_altitude_range_m": [float(np.min(altitude)), float(np.max(altitude))],
        "peak_absolute_altitude_error_m": float(np.max(np.abs(altitude - REQUEST.altitude_m))),
        "peak_absolute_bank_deg": float(np.max(np.abs(bank))),
        "peak_absolute_vertical_acceleration_m_s2": peak_vertical_acceleration,
        "peak_wind_readback_component_error_m_s": wind_error,
        "actual_position_neu_m": np.column_stack((ne, altitude)).tolist(),
        "signed_cross_track_m": across.tolist(),
        "trace": {key: value.tolist() for key, value in trace.items()},
    }


def compare_wind_tracking(forecast):
    """Run two fresh closed-loop simulations and keep each complete result."""
    if forecast.valid_until_s < DURATION_S:
        raise ValueError(f"wind forecast validity must cover the full {DURATION_S:g} s tracking window")
    north, east = forecast.velocity_xy_mps
    if abs(east) >= REQUEST.airspeed_m_s:
        raise ValueError("forecast crosswind leaves no northward airspeed at the reference speed")
    heading_rad = -math.asin(east / REQUEST.airspeed_m_s)
    if REQUEST.airspeed_m_s * math.cos(heading_rad) + north <= 0.:
        raise ValueError("forecast leaves no positive northbound groundspeed at the reference speed")
    headings = {"baseline": 0., "forecast": math.degrees(heading_rad) % 360.}
    report = {
        "schema": "swarmtraj-wind-tracking-comparison-v1",
        "status": "technical_failure",
        "dt_s": DT_S,
        "duration_s": DURATION_S,
        "time_s": TIME_S.tolist(),
        "frame": "local north, east, up in SI; forecast world X maps to north and Y to east",
        "injected_wind_ned_m_s": list(INJECTED_NED_M_S),
        "wind_forecast": forecast.record(),
        "trim_request": asdict(REQUEST),
        "ground_line": {
            "origin_latitude_deg": 0.,
            "origin_longitude_deg": 0.,
            "origin_neu_m": [0., 0., REQUEST.altitude_m],
            "direction_neu": [1., 0., 0.],
            "nominal_samples_neu_m": np.column_stack((
                TIME_S * REQUEST.airspeed_m_s, np.zeros_like(TIME_S),
                np.full_like(TIME_S, REQUEST.altitude_m),
            )).tolist(),
        },
        "assumptions": [
            "Both runs hold altitude and true heading with the bundled C172 autopilot, "
            "with throttle held at the independently initialized calm-trim setting.",
            "The same northbound ground line is scored in each run. The forecast mean supplies "
            "a fixed crosswind crab angle; the north component only checks positive progress. "
            "Forecast uncertainty is metadata.",
            "Cross-track is signed east displacement from the supporting line. All 3001 samples, "
            "including engagement and the final sample, enter RMS, p95 and peak calculations.",
            "North/east displacement projects JSBSim Earth-fixed positions into the initial tangent plane; "
            "the up component is MSL altitude. Wind and ground-velocity traces use north/east/down.",
            "Envelope checks use the illustrative stock C172P bench profile, sampled aerodynamic "
            "lift over weight and finite differences. They do not bound excursions between samples.",
        ],
        "cases": {},
    }
    import jsbsim

    try:
        stock_root, profile, report["jsbsim"] = load_tracking_fixture(jsbsim)
        report["envelope_profile"] = profile.record()
        with TemporaryDirectory(prefix="c172p-wind-") as directory:
            root = Path(directory)
            report["jsbsim"]["wired_aircraft_xml_sha256"] = stage_airframe(
                stock_root, root, report["jsbsim"]["model_sha256"],
            )
            for name, heading_deg in headings.items():
                case = {"heading_setpoint_deg": heading_deg, "altitude_setpoint_m": REQUEST.altitude_m}
                try:
                    case.update(score(run_tracking(jsbsim, root, heading_deg), profile))
                except (OSError, RuntimeError, ValueError) as error:
                    case.update(status="technical_failure", error=str(error))
                report["cases"][name] = case
        baseline, compensated = (report["cases"][name] for name in headings)
        if any(case["status"] != "completed" for case in (baseline, compensated)):
            return report
        if any(baseline["trace"][key][0] != compensated["trace"][key][0] for key in baseline["trace"]):
            raise RuntimeError("the independently initialized runs have different initial observations")
        metrics = ("rms_m", "p95_absolute_m", "peak_absolute_m")
        report["forecast_minus_baseline_cross_track"] = {
            key: compensated["cross_track"][key] - baseline["cross_track"][key] for key in metrics
        }
        report["status"] = "completed"
    except (OSError, RuntimeError, ValueError) as error:
        report["error"] = str(error)
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--wind-forecast", required=True, type=Path, help="Frozen versioned wind forecast JSON")
    parser.add_argument("--output", required=True, type=Path, help="New comparison report path")
    args = parser.parse_args(argv)
    if args.output.exists():
        parser.error("output exists; choose a new report path")
    try:
        report = compare_wind_tracking(load_wind_forecast(args.wind_forecast))
        serialized = json.dumps(report, indent=2, allow_nan=False)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("x", encoding="utf-8") as stream:
            stream.write(serialized + "\n")
    except (OSError, ValueError) as error:
        parser.error(str(error))
    except ImportError as error:
        print(f"JSBSim dependency unavailable: {error}", file=sys.stderr)
        return 2
    print(f"Wind tracking comparison {report['status']}. Report at {args.output}")
    return 0 if report["status"] == "completed" else 2


if __name__ == "__main__":
    raise SystemExit(main())
