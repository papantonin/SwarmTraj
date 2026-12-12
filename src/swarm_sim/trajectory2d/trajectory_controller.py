"""Own-aircraft timed-position inputs for offline civil survey simulation."""

from collections.abc import Sequence
from dataclasses import dataclass, field
from hashlib import sha256
import json
import math
from numbers import Real

import numpy as np

from .survey_reference import load_survey_reference

LOCAL_NEU_FRAME = "local_neu_displacement"
TIMED_TRAJECTORY_CAPABILITY = "timed_position_neu_v1"


def _finite(value):
    if isinstance(value, bool) or not isinstance(value, Real):
        raise ValueError("trajectory coordinates and times must be finite real numbers")
    try:
        result = float(value)
    except OverflowError as error:
        raise ValueError("trajectory coordinates and times must be finite real numbers") from error
    if not math.isfinite(result):
        raise ValueError("trajectory coordinates and times must be finite real numbers")
    return 0.0 if result == 0.0 else result


def _aircraft_id(value):
    if type(value) is not int or value < 1:
        raise ValueError("aircraft_id must be a positive integer")


def _require_capability(capability):
    if type(capability) is not str or capability != TIMED_TRAJECTORY_CAPABILITY:
        raise ValueError(f"controller must declare capability {TIMED_TRAJECTORY_CAPABILITY}")


def _samples(values):
    if not isinstance(values, (Sequence, np.ndarray)) or isinstance(values, (str, bytes, bytearray)):
        raise ValueError("trajectory requires numeric sample sequences")
    return values


@dataclass(frozen=True, slots=True)
class GeodeticOrigin:
    """Geodetic latitude and longitude in degrees, origin altitude in metres."""

    latitude_deg: float
    longitude_deg: float
    altitude_m: float

    def __post_init__(self):
        latitude = _finite(self.latitude_deg)
        longitude = _finite(self.longitude_deg)
        if not -90.0 <= latitude <= 90.0 or not -180.0 <= longitude <= 180.0:
            raise ValueError("geodetic origin is outside latitude or longitude bounds")
        object.__setattr__(self, "latitude_deg", latitude)
        object.__setattr__(self, "longitude_deg", longitude)
        object.__setattr__(self, "altitude_m", _finite(self.altitude_m))


@dataclass(frozen=True, slots=True)
class TimedTrajectory:
    """Samples on an elapsed-seconds clock starting at zero.

    Each sample is a north, east, up displacement in metres from the origin.
    The controller owns tracking between samples. The trajectory digest covers
    the normalized own-aircraft samples and their frame, origin and identity.
    The optional source digest identifies the validated survey archive.
    """

    aircraft_id: int
    frame: str
    origin: GeodeticOrigin
    time_s: tuple[float, ...]
    position_neu_m: tuple[tuple[float, float, float], ...]
    source_sha256: str | None = None
    trajectory_sha256: str = field(init=False)

    def __post_init__(self):
        _aircraft_id(self.aircraft_id)
        if type(self.frame) is not str or self.frame != LOCAL_NEU_FRAME:
            raise ValueError(f"trajectory frame must be {LOCAL_NEU_FRAME}")
        if type(self.origin) is not GeodeticOrigin:
            raise ValueError("trajectory requires a GeodeticOrigin")
        digest = self.source_sha256
        if digest is not None and (
            type(digest) is not str or len(digest) != 64
            or any(character not in "0123456789abcdef" for character in digest)
        ):
            raise ValueError("invalid source SHA-256")
        try:
            time_s = tuple(_finite(t) for t in _samples(self.time_s))
            position = tuple(
                tuple(_finite(axis) for axis in _samples(row))
                for row in _samples(self.position_neu_m)
            )
        except TypeError as error:
            raise ValueError("trajectory requires time_s and position_neu_m sample sequences") from error
        if len(time_s) < 2 or time_s[0] != 0.0 or any(
            right <= left for left, right in zip(time_s, time_s[1:])
        ):
            raise ValueError("trajectory requires strictly increasing sample times starting at zero")
        if len(position) != len(time_s) or any(len(row) != 3 for row in position):
            raise ValueError("trajectory requires one north, east, up position for each time")
        object.__setattr__(self, "time_s", time_s)
        object.__setattr__(self, "position_neu_m", position)
        identity = {
            "capability": TIMED_TRAJECTORY_CAPABILITY,
            "aircraft_id": self.aircraft_id,
            "frame": self.frame,
            "origin": [self.origin.latitude_deg, self.origin.longitude_deg, self.origin.altitude_m],
            "time_s": time_s,
            "position_neu_m": position,
        }
        encoded = json.dumps(identity, sort_keys=True, separators=(",", ":"), allow_nan=False)
        object.__setattr__(self, "trajectory_sha256", sha256(encoded.encode("utf-8")).hexdigest())


def make_controller_trajectory(
    *, aircraft_id, frame, origin, time_s, position_neu_m, capability=None,
):
    """Freeze in-memory samples after checking the declared controller capability."""
    _require_capability(capability)
    return TimedTrajectory(aircraft_id, frame, origin, time_s, position_neu_m)


def load_controller_trajectory(path, aircraft_id, *, capability=None):
    """Project existing timed samples from one validated survey archive row."""
    _require_capability(capability)
    _aircraft_id(aircraft_id)
    archive = load_survey_reference(path)
    for aircraft in archive["aircraft"]:
        if aircraft["aircraft_id"] == aircraft_id:
            return TimedTrajectory(
                aircraft_id,
                archive["frame"],
                GeodeticOrigin(**aircraft["origin"]),
                aircraft["time_s"],
                aircraft["position_neu_m"],
                source_sha256=archive["sha256"],
            )
    raise ValueError(f"aircraft_id {aircraft_id} is absent from the survey archive")
