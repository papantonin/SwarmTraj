"""Replay a single initialized civil survey leg with the bundled stock autopilot.

The historical paired comparison engages altitude hold after its filter has seen
the default zero-foot setpoint during trim. The stock altitude-error summer
clips that error at -100 ft and its lag carries the descent demand into the
first measured steps. The survey starts at its assigned heading and exposes the
intended altitude reference to the stock filter during trim, with hold disabled.
It then measures every step from engagement through the end of the leg.
"""

from dataclasses import replace
from functools import lru_cache
import math
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from compare_wind_tracking import (
    AXES, DT_S, REQUEST, load_tracking_fixture, observe, run_tracking, score, stage_airframe,
)
from jsbsim_wind import air_velocity_ne, estimate_wind_ne, wind_corrected_velocity
from validate_jsbsim_maneuvers import METRES_PER_FOOT, initialize, trim


# Match the existing local estimator's 1.5 s time constant at the survey tick.
WIND_FILTER_WEIGHT = -math.expm1(-DT_S / 1.5)


def _local_wind_request(previous, observation, reference_ne):
    north, east, _ = observation["ground_velocity_ned_m_s"]
    state = {**observation, "north_speed_m_s": north, "east_speed_m_s": east}
    estimated = estimate_wind_ne(previous, state, air_velocity_ne(state), WIND_FILTER_WEIGHT)
    north, east = reference_ne
    desired = wind_corrected_velocity(math.hypot(north, east), math.atan2(east, north),
                                      0., estimated)
    return estimated, math.degrees(math.atan2(desired[1], desired[0])) % 360., math.hypot(*desired)


@lru_cache(maxsize=1)
def _survey_fixture(jsbsim):
    stock_root, profile, provenance = load_tracking_fixture(jsbsim)
    directory = TemporaryDirectory(prefix="c172p-survey-")
    try:
        provenance["wired_aircraft_xml_sha256"] = stage_airframe(
            stock_root, Path(directory.name), provenance["model_sha256"],
        )
    except Exception:
        directory.cleanup()
        raise
    return directory, profile, provenance


def run_survey_leg(heading_deg, longitude_deg, wind_ne_m_s):
    """Run a fresh 30 s plant at the equator and score its heading-aligned line.

    Heading and longitude are degrees. The wind components are flow-to north
    and east in m/s. Times and ECEF positions are actual measured samples.
    """
    north, east = wind_ne_m_s
    if not all(map(math.isfinite, (heading_deg, longitude_deg, north, east))):
        raise ValueError("survey heading, longitude and wind must be finite")
    if not -180. <= longitude_deg <= 180.:
        raise ValueError("survey longitude must be within [-180, 180] degrees")
    import jsbsim

    heading_deg %= 360.
    wind_ned_m_s = (north, east, 0.)
    directory, profile, provenance = _survey_fixture(jsbsim)
    trace = run_tracking(
        jsbsim, Path(directory.name), heading_deg, initial_heading_deg=heading_deg,
        longitude_deg=longitude_deg, wind_ned_m_s=wind_ned_m_s,
        initialize_ap_references=True,
    )
    result = score(
        trace, profile, heading_deg=heading_deg, longitude_deg=longitude_deg,
        wind_ned_m_s=wind_ned_m_s,
    )
    return {
        **result,
        "time_s": result["trace"]["time_s"],
        "earth_fixed_position_xyz_m": result["trace"]["earth_fixed_position_xyz_m"],
        "jsbsim": {**provenance, "model_sha256": dict(provenance["model_sha256"]),
                   "autopilot_sha256": dict(provenance["autopilot_sha256"])},
    }


def run_survey_reference(heading_deg, latitude_deg, longitude_deg, altitude_m,
                         airspeed_m_s, time_s, injected_ned_m_s, *, local_ground_reference_ne=None):
    """Follow one aircraft's scheduled headings using stock heading and altitude hold.

    Entry i supplies the heading and true wind for the step starting at time i.
    The last clock entry is an observation, with no subsequent injection.
    """
    import jsbsim

    directory, profile, provenance = _survey_fixture(jsbsim)
    request = replace(REQUEST, altitude_m=altitude_m, airspeed_m_s=airspeed_m_s)
    fdm = initialize(jsbsim, Path(directory.name), request, dt=DT_S,
                     latitude_deg=latitude_deg, longitude_deg=longitude_deg,
                     heading_deg=heading_deg[0])
    altitude_setpoint = fdm["position/h-agl-ft"]
    fdm["ap/altitude_setpoint"] = altitude_setpoint
    fdm["ap/heading_setpoint"] = heading_deg[0]
    _, converged = trim(jsbsim, fdm, request)
    if not converged:
        raise RuntimeError("JSBSim calm trim did not converge")

    attitude = [fdm[f"attitude/{axis}-deg"] for axis in ("phi", "theta", "psi")]
    ground = [fdm[f"velocities/v-{axis}-fps"] for axis in AXES]
    throttle = fdm["fcs/throttle-cmd-norm"]
    north, east, _ = injected_ned_m_s[0]
    fdm["ic/vw-mag-fps"] = math.hypot(north, east) / METRES_PER_FOOT
    fdm["ic/vw-dir-deg"] = math.degrees(math.atan2(east, north)) % 360.
    for axis, value in zip(("phi", "theta", "psi-true"), attitude, strict=True):
        fdm[f"ic/{axis}-deg"] = value
    for axis, value, wind in zip("ned", ground, injected_ned_m_s[0], strict=True):
        fdm[f"ic/v{axis}-fps"] = value + wind / METRES_PER_FOOT
    if not fdm.run_ic():
        raise RuntimeError("JSBSim wind initialization failed")
    fdm["fcs/throttle-cmd-norm"] = throttle
    start_time = fdm["simulation/sim-time-sec"]
    samples = [observe(fdm, start_time)]
    if abs(samples[0]["airspeed_m_s"] - airspeed_m_s) > 0.25:
        raise RuntimeError("JSBSim wind initialization did not preserve the trim airspeed")
    fdm["ap/altitude_setpoint"] = altitude_setpoint
    fdm["ap/heading_hold"] = 1.
    fdm["ap/altitude_hold"] = 1.
    step_controls = []
    estimated = (0., 0.)
    speed_floor = max(profile.limits.min_speed, profile.flight.stall_speed * profile.flight.stall_margin)
    speed_ceiling = profile.limits.max_speed
    for index, (heading, wind) in enumerate(zip(heading_deg[:-1], injected_ned_m_s, strict=True)):
        requested_heading = heading
        requested_speed = airspeed_m_s
        heading_defined = True
        if local_ground_reference_ne is not None:
            # Construct the controller input from own-channel measurements only.
            measurement = {key: samples[-1][key] for key in (
                "ground_velocity_ned_m_s", "angle_of_attack_deg", "sideslip_deg",
                "bank_deg", "pitch_deg", "heading_deg", "airspeed_m_s",
            )}
            estimated, requested_heading, requested_speed = _local_wind_request(
                estimated, measurement, local_ground_reference_ne[index],
            )
            heading_defined = requested_speed > 1e-6
        fdm["ap/heading_setpoint"] = requested_heading if heading_defined else heading
        applied_heading = fdm["ap/heading_setpoint"]
        for axis, component in zip(AXES, wind, strict=True):
            fdm[f"atmosphere/wind-{axis}-fps"] = component / METRES_PER_FOOT
        if not fdm.run():
            raise RuntimeError("JSBSim stopped before the end of the survey reference")
        samples.append(observe(fdm, start_time))
        roll_sum = fdm["fcs/roll-trim-sum"]
        pitch_sum = fdm["fcs/pitch-trim-sum"]
        step_controls.append({
            "archived_heading_deg": float(heading),
            "requested_heading_deg": requested_heading if heading_defined else None,
            "applied_heading_setpoint_deg": applied_heading,
            "requested_airspeed_m_s": requested_speed,
            "applied_airspeed_setpoint_m_s": None,
            "airspeed_request_outside_profile": not speed_floor <= requested_speed <= speed_ceiling,
            "heading_error_at_stock_limit": abs(fdm["fcs/heading-corrected"]) >= 30.,
            "altitude_pid_at_stock_limit": abs(fdm["fcs/altitude-hold-pid"]) >= 1.,
            "roll_sum_at_stock_limit": abs(roll_sum) >= 1.,
            "pitch_sum_at_stock_limit": abs(pitch_sum) >= 1.,
            "applied_roll_sum_norm": roll_sum,
            "applied_pitch_sum_norm": pitch_sum,
            "trim_throttle_command_norm": throttle,
            "throttle_at_limit": samples[-1]["throttle_norm"] in (0., 1.),
            "estimated_wind_ne_m_s": estimated if local_ground_reference_ne is not None else None,
        })
    trace = {key: np.asarray([row[key] for row in samples]) for key in samples[0]}
    if trace["time_s"].shape != time_s.shape or not np.allclose(
        trace["time_s"], time_s, rtol=0., atol=1e-8,
    ):
        raise RuntimeError("JSBSim clock disagrees with the survey reference")
    return score(trace, profile, heading_deg=heading_deg[0], longitude_deg=longitude_deg,
                 wind_ned_m_s=np.vstack((injected_ned_m_s[0], injected_ned_m_s))) | {
        "jsbsim": provenance,
        "step_controls": step_controls,
        "airspeed_request_profile_bounds_m_s": [speed_floor, speed_ceiling],
    }
