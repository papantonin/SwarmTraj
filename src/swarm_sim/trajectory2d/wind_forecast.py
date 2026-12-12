"""Recorded horizontal wind forecast at mission designation."""

from dataclasses import dataclass
import json
import math
from pathlib import Path


_FORMAT = {
    "schema_version": 1,
    "frame": "world_xy",
    "units": "m/s",
    "direction": "flow_to",
}
_MEASUREMENTS = (
    "velocity_xy_mps", "issued_at_s", "valid_from_s", "valid_until_s",
    "uncertainty_mps", "source",
)


def _finite(value, name):
    try:
        if type(value) in (int, float) and math.isfinite(value):
            return float(value)
    except OverflowError:
        pass
    raise ValueError(f"wind forecast {name} must be a finite number")


@dataclass(frozen=True, slots=True)
class WindForecast:
    """Horizontal flow-to vector in simulation world axes and SI units.

    All times are mission seconds relative to designation (t=0).
    Uncertainty is a nonnegative scalar speed magnitude in m/s.
    """

    velocity_xy_mps: tuple[float, float]
    issued_at_s: float
    valid_from_s: float
    valid_until_s: float
    uncertainty_mps: float
    source: str

    def __post_init__(self):
        velocity = self.velocity_xy_mps
        if type(velocity) not in (tuple, list) or len(velocity) != 2:
            raise ValueError("wind forecast velocity_xy_mps must have two components")
        object.__setattr__(self, "velocity_xy_mps", tuple(_finite(v, "velocity_xy_mps") for v in velocity))
        for name in ("issued_at_s", "valid_from_s", "valid_until_s", "uncertainty_mps"):
            object.__setattr__(self, name, _finite(getattr(self, name), name))
        if self.issued_at_s > 0:
            raise ValueError("wind forecast must have been issued by designation (t=0)")
        if self.valid_from_s >= self.valid_until_s:
            raise ValueError("wind forecast validity interval must have positive duration")
        if not self.valid_from_s <= 0 <= self.valid_until_s:
            raise ValueError("wind forecast validity interval must cover designation (t=0)")
        if self.uncertainty_mps < 0:
            raise ValueError("wind forecast uncertainty_mps must be nonnegative")
        if type(self.source) is not str or not self.source.strip():
            raise ValueError("wind forecast source must be a nonblank string")

    @classmethod
    def from_record(cls, record):
        """Validate a versioned JSON input or archived forecast record."""
        if type(record) is not dict or record.keys() != _FORMAT.keys() | set(_MEASUREMENTS):
            raise ValueError("wind forecast must contain exactly the v1 fields")
        for name, expected in _FORMAT.items():
            if type(record[name]) is not type(expected) or record[name] != expected:
                raise ValueError(f"wind forecast {name} must be {expected!r}")
        return cls(**{name: record[name] for name in _MEASUREMENTS})

    @classmethod
    def from_mission_document(cls, document):
        """Read optional forecast provenance from a mission archive."""
        if "wind_forecast" not in document:
            return None
        return cls.from_record(document["wind_forecast"])

    def record(self):
        """Return the versioned JSON record with a detached velocity array."""
        return {
            **_FORMAT,
            "velocity_xy_mps": list(self.velocity_xy_mps),
            "issued_at_s": self.issued_at_s,
            "valid_from_s": self.valid_from_s,
            "valid_until_s": self.valid_until_s,
            "uncertainty_mps": self.uncertainty_mps,
            "source": self.source,
        }


def _unique_fields(pairs):
    record = dict(pairs)
    if len(record) != len(pairs):
        raise ValueError("wind forecast JSON contains duplicate fields")
    return record


def load_wind_forecast(path):
    """Load a versioned JSON wind forecast from disk."""
    record = json.loads(Path(path).read_text(encoding="utf-8"), object_pairs_hook=_unique_fields)
    return WindForecast.from_record(record)
