"""Frozen-forecast reference interchange for a two-strip civilian simulation.

Each aircraft starts at its own geodetic origin. Position samples are local
north, east and up displacements from that origin. Air heading is clockwise
from north. The digest covers the canonical UTF-8 JSON with the top-level
SHA-256 field omitted, including the trailing newline.
"""

from hashlib import sha256
import json
import math
from pathlib import Path

import numpy as np

from .aircraft_profiles import aircraft_profile_from_dict
from .flight3d import air_velocity, derivative, envelope_ok, trim_control
from .native_backend import rollout
from .planning import Config
from .wind_forecast import WindForecast

DURATION_S = 30
RATE_HZ = 100
AIRSPEED_M_S = 44.0
ALTITUDE_M = 100.0
SPACING_M = 120.0
EARTH_EQUATORIAL_RADIUS_M = 6_378_137.0
MAX_GROUND_SPEED_M_S = 75.0
DEFAULT_FORECAST = WindForecast((0., 2.), 0., 0., 30., 0., "Nominal synthetic survey forecast")
AIR_COLUMNS = ("airspeed_m_s", "air_heading_rad", "flight_path_angle_rad", "bank_rad")
_TIME = np.arange(DURATION_S * RATE_HZ + 1) / RATE_HZ
_TIME.setflags(write=False)
_FORMAT = {
    "schema_version": 1,
    "scenario": "civilian_parallel_survey",
    "frame": "local_neu_displacement",
    "air_reference_columns": list(AIR_COLUMNS),
}


def _canonical(record):
    return (json.dumps(record, sort_keys=True, separators=(",", ":"), allow_nan=False) + "\n").encode("utf-8")


def _wind(forecast):
    if not isinstance(forecast, WindForecast) or forecast.valid_until_s < DURATION_S:
        raise ValueError("frozen forecast must cover the full 30 s survey")
    return (*forecast.velocity_xy_mps, 0.)


def _origin(aircraft_id):
    east_m = (aircraft_id - 1) * SPACING_M
    return {
        "latitude_deg": 0.,
        "longitude_deg": math.degrees(east_m / (EARTH_EQUATORIAL_RADIUS_M + ALTITUDE_M)),
        "altitude_m": ALTITUDE_M,
    }


def _initial(wind):
    if abs(wind[1]) >= AIRSPEED_M_S:
        raise ValueError("forecast crosswind leaves no northbound solution")
    heading = -math.asin(wind[1] / AIRSPEED_M_S)
    return np.array([0., 0., ALTITUDE_M, AIRSPEED_M_S, heading, 0., 0.])


def _commands(initial, config, bend):
    # A raised-cosine bank pulse starts and ends wings-level with zero nominal
    # roll rate. Midpoint trim keeps the held-command integration near level.
    bank = np.zeros_like(_TIME)
    if bend:
        bank = math.radians(1.) * np.sin(np.pi * _TIME / DURATION_S) ** 2
    mid_bank = (bank[:-1] + bank[1:]) / 2.
    controls = []
    for bank_angle, roll_rate in zip(mid_bank, np.diff(bank) * RATE_HZ, strict=True):
        trim = initial.copy()
        trim[-1] = bank_angle
        control = trim_control(trim, config.flight)
        control[-1] = roll_rate
        controls.append(control)
    return np.asarray(controls)


def _check_strip(states, controls, config, wind):
    if not (envelope_ok(states[:-1], controls, config)
            and envelope_ok(states[1:], controls, config)):
        raise ValueError("survey reference exceeds the sampled C172P envelope")
    ground_velocity = air_velocity(states) + wind
    if (np.any(ground_velocity[:, 0] <= 0.)
            or np.any(np.linalg.norm(ground_velocity, axis=1) > MAX_GROUND_SPEED_M_S)):
        raise ValueError("forecast groundspeed lies outside the northbound survey case")
    # Each strip stays on its side of the midpoint between the two origins.
    # Reserve one sample interval of travel around the sampled corridor edge.
    if np.max(np.abs(states[:, 1])) + MAX_GROUND_SPEED_M_S / RATE_HZ >= SPACING_M / 2.:
        raise ValueError("survey reference leaves its parallel corridor")


def _config(profile):
    if profile.name != "c172p_jsbsim_approx":
        raise ValueError("survey requires the illustrative C172P profile")
    return profile.apply(Config(dt=1. / RATE_HZ, horizon=DURATION_S))


def generate_aircraft_reference(aircraft_id, forecast, profile, *, bend=False):
    """Generate one local strip using only its own ID and shared frozen inputs."""
    if type(aircraft_id) is not int or aircraft_id not in (1, 2):
        raise ValueError("survey aircraft ID must be 1 or 2")
    config = _config(profile)
    wind = _wind(forecast)
    initial = _initial(wind)
    controls = _commands(initial, config, bend)
    # Native checked rollout accepts calm wind only. Check the wind-integrated
    # states with the independent sampled envelope on both sides of each switch.
    path, reason = rollout(initial, controls, config, check=False, wind=wind)
    if path is None:
        raise RuntimeError(f"native survey rollout failed: {reason}")
    states, controls, _, _ = path
    _check_strip(states, controls, config, wind)
    position = states[:, :3] - initial[:3]
    return {
        "aircraft_id": aircraft_id,
        "model": "c172p",
        "origin": _origin(aircraft_id),
        "initial_state": dict(zip(AIR_COLUMNS, initial[3:].tolist(), strict=True)),
        "time_s": _TIME.tolist(),
        "position_neu_m": position.tolist(),
        "air_reference": states[:, 3:].tolist(),
    }


def generate_survey_reference(forecast, profile, *, bend=False):
    """Generate two independent strips and fingerprint the interchange record."""
    aircraft = [generate_aircraft_reference(i, forecast, profile, bend=bend) for i in (1, 2)]
    record = {
        **_FORMAT,
        "air_reference_columns": list(AIR_COLUMNS),
        "shape": "shallow_bend" if bend else "straight",
        "wind_forecast": forecast.record(),
        "point_mass_profile": profile.record(),
        "aircraft": aircraft,
    }
    return {**record, "sha256": sha256(_canonical(record)).hexdigest()}


def _unique_fields(pairs):
    record = dict(pairs)
    if len(record) != len(pairs):
        raise ValueError("survey JSON contains duplicate fields")
    return record


def _samples(values, shape):
    array = np.asarray(values)
    if array.shape != shape or array.dtype.kind not in "fi" or not np.isfinite(array).all():
        raise ValueError(f"survey samples must be finite numbers with shape {shape}")
    return array


def _validate(record):
    fields = _FORMAT.keys() | {"shape", "wind_forecast", "point_mass_profile", "aircraft"}
    if type(record) is not dict or record.keys() != fields | {"sha256"}:
        raise ValueError("invalid survey reference fields")
    if any(type(record[k]) is not type(v) or record[k] != v for k, v in _FORMAT.items()):
        raise ValueError("unsupported survey reference format")
    content = {k: record[k] for k in fields}
    if record["sha256"] != sha256(_canonical(content)).hexdigest():
        raise ValueError("survey reference SHA-256 mismatch")
    if record["shape"] not in ("straight", "shallow_bend"):
        raise ValueError("unsupported survey reference shape")
    wind = _wind(WindForecast.from_record(record["wind_forecast"]))
    initial = _initial(wind)
    profile_record = record["point_mass_profile"]
    if type(profile_record) is not dict or profile_record.keys() != {"sha256", "profile"}:
        raise ValueError("invalid survey profile record")
    profile = aircraft_profile_from_dict(profile_record["profile"])
    if profile_record["sha256"] != profile.sha256:
        raise ValueError("survey profile SHA-256 mismatch")
    config = _config(profile)
    controls = _commands(initial, config, record["shape"] == "shallow_bend")
    rows = record["aircraft"]
    if type(rows) is not list or len(rows) != 2:
        raise ValueError("survey requires exactly two aircraft")
    expected_initial = dict(zip(AIR_COLUMNS, initial[3:].tolist(), strict=True))
    for aircraft_id, craft in enumerate(rows, start=1):
        if (type(craft) is not dict or craft.keys() != {
            "aircraft_id", "model", "origin", "initial_state", "time_s", "position_neu_m", "air_reference",
        } or type(craft["aircraft_id"]) is not int or craft["aircraft_id"] != aircraft_id
                or craft["model"] != "c172p" or craft["origin"] != _origin(aircraft_id)
                or craft["initial_state"] != expected_initial):
            raise ValueError("invalid survey aircraft identity, origin or initialization")
        if not np.array_equal(_samples(craft["time_s"], _TIME.shape), _TIME):
            raise ValueError("invalid survey sample clock")
        position = _samples(craft["position_neu_m"], (_TIME.size, 3))
        air = _samples(craft["air_reference"], (_TIME.size, 4))
        if np.any(position[0] != 0.) or not np.array_equal(air[0], initial[3:]):
            raise ValueError("survey trace differs from its initialization")
        states = np.column_stack((position + initial[:3], air))
        _check_strip(states, controls, config, wind)
        midpoint = (states[:-1] + states[1:]) / 2.
        expected_air_step = derivative(midpoint, controls, config.flight)[:, 3:] / RATE_HZ
        if not np.allclose(np.diff(air, axis=0), expected_air_step, rtol=0., atol=1e-8):
            raise ValueError("survey air reference disagrees with the declared flight profile and shape")
        # Check the sampled displacement against ground velocity reconstructed
        # from the archived air states and designation wind.
        velocity = air_velocity(states) + wind
        expected_step = (velocity[:-1] + velocity[1:]) / (2 * RATE_HZ)
        if not np.allclose(np.diff(position, axis=0), expected_step, rtol=0., atol=1e-7):
            raise ValueError("survey positions disagree with air reference and forecast")
    for key in ("position_neu_m", "air_reference"):
        if rows[0][key] != rows[1][key]:
            raise ValueError("survey strips must be parallel translations")
    return record


def write_survey_reference(path, record):
    """Write a validated canonical UTF-8 JSON reference."""
    Path(path).write_bytes(_canonical(_validate(record)))


def load_survey_reference(path):
    """Read and validate the versioned simulation reference without native replay."""
    return _validate(json.loads(Path(path).read_text(encoding="utf-8"), object_pairs_hook=_unique_fields))
