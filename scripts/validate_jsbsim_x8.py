"""Prepare the pinned Skywalker X8 and replay a planned flight in JSBSim."""

import argparse
from dataclasses import asdict
import hashlib
import json
import math
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
from urllib.request import urlopen
import xml.etree.ElementTree as ET

from scipy.optimize import least_squares

from jsbsim_aircraft_bindings import SCHEMA
from swarm_sim.trajectory2d import Config, Snapshot, load_aircraft_profile, plan_mission
from swarm_sim.trajectory2d.planning import mission_document
from validate_jsbsim_maneuvers import METRES_PER_FOOT, Maneuver, initialize
from validate_jsbsim_replay import AircraftReplay, DT_S, main as replay_main, observe_aircraft


REVISION = "64f9e85a6492652ab2e7b0889c04f708f3d9c7eb"
PROJECT_AIRSIM = f"https://raw.githubusercontent.com/iamaisim/ProjectAirSim/{REVISION}/core_sim/jsbsim/models"
SOURCE_XML = "source/projectairsim-x8.xml"
EFFECTIVE_XML = "aircraft/x8/x8.xml"
SOURCES = {
    SOURCE_XML: (f"{PROJECT_AIRSIM}/{EFFECTIVE_XML}",
                 "d40c4925f0281796ac8a6f2c849bf6b990fdbc18a9b12d4c0926d4c6bec708d9"),
    "engine/electric800W.xml": (f"{PROJECT_AIRSIM}/engine/electric800W.xml",
                                "d38437bf4fbf91dbafb59bc8c8f86b984bd7065d6a7b1b29c827deebf14f880d"),
    "engine/direct.xml": ("https://raw.githubusercontent.com/JSBSim-Team/jsbsim/v1.3.3/engine/direct.xml",
                          "f116b6f6d25d4b2b46c2f0faa713e85d0064db7a634105bc96e391fb52e4dde5"),
}
INERTIAS_KG_M2 = {"ixx": "0.325", "iyy": "0.140", "izz": "0.400", "ixz": "0.029"}
AILERON_YAW_COEFFICIENT = "-0.00339"
THRUST_LIMIT_N = 22.
NEWTONS_PER_POUND_FORCE = 4.4482216152605
# FGElectric passes ft-lbf/s to the direct thruster, which interprets it as lbf.
JSBSIM_THROTTLE_PER_UNIT_COMMAND = THRUST_LIMIT_N * METRES_PER_FOOT / 800.
TRIM_SPEEDS_M_S = (16., 20., 23.)
TRIM_ALTITUDE_M = 120.
TRIM_RESIDUAL_LIMIT = 1e-5
HOLD_DURATION_S = 5.
HOLD_LIMITS = {"altitude_m": 0.25, "airspeed_m_s": 0.2, "flight_path_deg": 0.3, "bank_deg": 0.5}
DEFAULT_ROOT = Path("results/jsbsim-models/x8-swarmtraj-v1")
PROFILE = Path(__file__).resolve().parents[1] / "examples/aircraft/skywalker_x8_jsbsim_approx.json"


def corrected_xml(source):
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    model = ET.fromstring(source, parser=parser)
    mass_balance = model.find("./mass_balance")
    # Løw-Hansen Eq. (24) uses -Ixz in the body-frame inertia matrix.
    mass_balance.set("negated_crossproduct_inertia", "false")
    for axis, value in INERTIAS_KG_M2.items():
        mass_balance.find(axis).text = value
    model.find(".//function[@name='aero/coefficient/Cnda']/product/value").text = AILERON_YAW_COEFFICIENT
    # Benchmark telemetry is written to the replay output, never to the model cache.
    model.remove(model.find("./output"))
    return ET.tostring(model, encoding="utf-8", xml_declaration=True)


def cache_bytes(path, contents):
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(dir=path.parent, delete=False) as stream:
        temporary = Path(stream.name)
        try:
            stream.write(contents)
            stream.close()
            try:
                os.link(temporary, path)
            except FileExistsError:
                if path.read_bytes() != contents:
                    raise ValueError(f"X8 model cache differs at {path}")
        finally:
            temporary.unlink()


def prepare_model(root, *, fetch):
    fingerprints = {}
    source = None
    for relative, (url, digest) in SOURCES.items():
        path = root / relative
        missing = not path.is_file()
        if missing and not fetch:
            raise ValueError(f"Missing X8 asset {path}. Run validate_jsbsim_x8.py --fetch-model.")
        if missing:
            with urlopen(url, timeout=15) as response:
                contents = response.read()
        else:
            contents = path.read_bytes()
        if hashlib.sha256(contents).hexdigest() != digest:
            raise ValueError(f"X8 model hash mismatch for {path}")
        if missing:
            cache_bytes(path, contents)
        fingerprints[relative] = digest
        if relative == SOURCE_XML:
            source = contents
    effective = corrected_xml(source)
    path = root / EFFECTIVE_XML
    if not path.is_file() and fetch:
        cache_bytes(path, effective)
    if not path.is_file() or path.read_bytes() != effective:
        raise ValueError(f"Missing or modified effective X8 model at {path}")
    fingerprints[EFFECTIVE_XML] = hashlib.sha256(effective).hexdigest()
    return fingerprints


def solve_level_trim(jsbsim, root, request, *, thrust_cap_n=THRUST_LIMIT_N, **pose):
    if (abs(request.bank_deg) > 1e-8 or abs(request.flight_path_deg) > 1e-8
            or not TRIM_SPEEDS_M_S[0] <= request.airspeed_m_s <= TRIM_SPEEDS_M_S[-1]):
        raise ValueError("X8 initial trim requires level flight and an airspeed between 16 and 23 m/s")
    fdm = initialize(jsbsim, root, request, model="x8", dt=DT_S, **pose)

    def evaluate(parameters):
        alpha, elevator, throttle = parameters
        fdm["ic/alpha-deg"] = alpha
        fdm["ic/gamma-deg"] = 0.
        if not fdm.run_ic():
            raise RuntimeError("JSBSim could not reinitialize the X8 trim")
        # The source XML accepts direct pitch/roll commands and has no trim-tab inputs.
        fdm["fcs/elevator-cmd-norm"] = elevator
        fdm["fcs/throttle-cmd-norm"] = throttle * JSBSIM_THROTTLE_PER_UNIT_COMMAND
        fdm.suspend_integration()
        try:
            if not fdm.run():
                raise RuntimeError("JSBSim stopped while evaluating the X8 trim")
            linear = [fdm[f"accelerations/{axis}dot-ft_sec2"] * METRES_PER_FOOT for axis in "uvw"]
            angular = [fdm[f"accelerations/{axis}dot-rad_sec2"] for axis in "pqr"]
        finally:
            fdm.resume_integration()
        return linear, angular

    def longitudinal_residual(parameters):
        (ax, _, az), (_, pitch_rate_derivative, _) = evaluate(parameters)
        return ax, az, pitch_rate_derivative

    throttle_limit = thrust_cap_n / THRUST_LIMIT_N
    solution = least_squares(longitudinal_residual, [3., 0., min(0.2, throttle_limit / 2.)],
                             bounds=([-5., -1., 0.], [12., 1., throttle_limit]), max_nfev=60)
    linear, angular = evaluate(solution.x)
    if not solution.success or any(not math.isfinite(value) or abs(value) > TRIM_RESIDUAL_LIMIT
                                   for value in (*linear, *angular)):
        raise ValueError(f"X8 trim acceleration residual exceeds tolerance at {request.airspeed_m_s:g} m/s")
    alpha, elevator, throttle = map(float, solution.x)
    commands = {"throttle": throttle, "elevator": elevator, "aileron": 0., "rudder": 0.}
    measured_thrust = fdm["propulsion/engine/thrust-lbs"] * NEWTONS_PER_POUND_FORCE
    if not math.isclose(measured_thrust, throttle * THRUST_LIMIT_N, rel_tol=1e-5, abs_tol=1e-6):
        raise ValueError("Measured X8 trim thrust differs from the declared direct-thrust mapping")
    return fdm, commands, {
        "angle_of_attack_deg": alpha,
        "trim_commands": commands,
        "trim_thrust_n": measured_thrust,
        "linear_acceleration_residual_m_s2": linear,
        "angular_acceleration_residual_rad_s2": angular,
    }


def characterize_level_trim(jsbsim, root, speed):
    request = Maneuver(airspeed_m_s=speed, altitude_m=TRIM_ALTITUDE_M)
    fdm, _, record = solve_level_trim(jsbsim, root, request)
    targets = {"altitude_m": request.altitude_m, "airspeed_m_s": speed, "flight_path_deg": 0., "bank_deg": 0.}
    maximum = {key: 0. for key in targets}
    for sample in range(round(HOLD_DURATION_S / DT_S) + 1):
        if sample and not fdm.run():
            raise RuntimeError("JSBSim stopped during the X8 free-flight trim check")
        state = observe_aircraft(fdm)
        for key, target in targets.items():
            maximum[key] = max(maximum[key], abs(state[key] - target))
    return {**record, "request": asdict(request), "free_hold_duration_s": HOLD_DURATION_S,
            "maximum_hold_errors": maximum,
            "verified": all(maximum[key] <= limit for key, limit in HOLD_LIMITS.items())}


class X8Replay(AircraftReplay):
    """Track one simulated X8 starting from a straight, level trim."""

    course_lookahead_m = 50.
    altitude_lookahead_m = 55.
    slope_acceleration_fraction = 0.65
    along_track_gain = 0.14
    axial_feedforward = 0.153

    def __init__(self, jsbsim, root, plan, config, *, thrust_cap_n=THRUST_LIMIT_N, wind_compensation=False):
        self.thrust_cap_n = thrust_cap_n
        self.throttle_limit = thrust_cap_n / THRUST_LIMIT_N
        super().__init__(jsbsim, root, plan, config, model="x8", climb_command_fraction=0.90,
                         roll_rate_feedforward=0.035, wind_compensation=wind_compensation)
        actual = self.observe()
        x, y, altitude = plan.flight_states[0, :3]
        if math.dist((actual["x_m"], actual["y_m"], actual["altitude_m"]), (x, y, altitude)) > 0.1:
            raise ValueError(f"X8 initial position differs from the frozen snapshot for aircraft {plan.drone_id}")

    def initialize_trim(self, jsbsim, root, request, _model, _drone_id, **pose):
        fdm, commands, _ = solve_level_trim(jsbsim, root, request, thrust_cap_n=self.thrust_cap_n, **pose)
        return fdm, commands

    def write_command(self, axis, value):
        if axis == "throttle":
            value *= JSBSIM_THROTTLE_PER_UNIT_COMMAND
        super().write_command(axis, value)


def demo_mission(profile):
    config = profile.apply(Config(
        seed=7, approach_routing="tangent", planning_strategy="adaptive", initial_candidates=6,
        attempts=120, max_extra_loiter=40., target=(850., 130.), target_altitude=100.,
        target_radius=25., position_error=10., horizon=125., descent_angle_deg=3.,
    ))
    snapshots = (Snapshot(0, (0., 0., 0.1, 0.), 20., TRIM_ALTITUDE_M, 125.),)
    result = plan_mission(snapshots, config)
    if not result.validated:
        raise ValueError(f"X8 demonstration planning failed: {result.status}")
    return mission_document(result, config, snapshots, aircraft_profile=profile)


def save(path, record):
    with path.open("x", encoding="utf-8") as stream:
        json.dump(record, stream, indent=2, allow_nan=False)
        stream.write("\n")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model-root", type=Path, default=DEFAULT_ROOT, help="Cache for the pinned model assets")
    parser.add_argument("--fetch-model", action="store_true", help="Download and verify missing model assets")
    parser.add_argument("--output", type=Path, required=True, help="New directory for trim and replay results")
    args = parser.parse_args(argv)
    if args.output.exists():
        parser.error("output directory already exists")
    try:
        import jsbsim
    except ImportError:
        parser.error("Install the optional dependency with .venv/bin/python -m pip install -e '.[jsbsim]'")
    try:
        root = args.model_root.resolve()
        assets = prepare_model(root, fetch=args.fetch_model)
        trim_report = {
            "project_airsim_revision": REVISION, "assets": assets,
            "inertias_kg_m2": {axis: float(value) for axis, value in INERTIAS_KG_M2.items()},
            "aileron_yaw_coefficient": float(AILERON_YAW_COEFFICIENT),
            "thrust_limit_n": THRUST_LIMIT_N, "hold_limits": HOLD_LIMITS,
            "cases": [characterize_level_trim(jsbsim, root, speed) for speed in TRIM_SPEEDS_M_S],
        }
        args.output.mkdir(parents=True)
        save(args.output / "trim.json", trim_report)
        if not all(row["verified"] for row in trim_report["cases"]):
            print(f"X8 free-flight trim check failed. Report at {args.output / 'trim.json'}")
            return 2
        profile = load_aircraft_profile(PROFILE)
        mission_path, bindings_path = (args.output / filename for filename in ("mission.json", "bindings.json"))
        save(mission_path, demo_mission(profile))
        save(bindings_path, {"schema": SCHEMA, "aircraft": [{
            "drone_id": 0, "profile_sha256": profile.sha256, "model": "x8", "adapter": "x8_level",
            "root": os.path.relpath(root, args.output.resolve()), "assets": assets, "settings": {},
        }]})
    except (OSError, RuntimeError, ValueError) as error:
        parser.error(str(error))
    return replay_main(["--mission", str(mission_path), "--bindings", str(bindings_path),
                        "--output", str(args.output / "flight")])


if __name__ == "__main__":
    raise SystemExit(main())
