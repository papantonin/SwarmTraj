"""Regression coverage for designation-time wind forecast provenance."""

import hashlib
import json
from pathlib import Path
import runpy
import sys

import pytest

from swarm_sim.trajectory2d import Config
from swarm_sim.trajectory2d import native_backend, planning
from swarm_sim.trajectory2d.planning import Result, mission_document
from swarm_sim.trajectory2d.wind_forecast import WindForecast, load_wind_forecast


@pytest.fixture
def forecast_record():
    return {
        "schema_version": 1,
        "frame": "world_xy",
        "units": "m/s",
        "direction": "flow_to",
        "velocity_xy_mps": [2.5, -1.5],
        "issued_at_s": -10,
        "valid_from_s": -5,
        "valid_until_s": 90,
        "uncertainty_mps": 0.75,
        "source": "QA designation forecast",
    }


def write_forecast(path, record):
    path.write_text(json.dumps(record), encoding="utf-8")
    return path


def test_missing_forecast_preserves_historical_mission_fingerprint(monkeypatch):
    # Pin environment-dependent metadata to values used in the pre-forecast archive.
    monkeypatch.setattr(planning.np, "__version__", "fixture")
    monkeypatch.setattr(native_backend, "identity", lambda: {"fixture": 1})

    document = mission_document(Result("no_candidate", "historical fixture"), Config(), ())

    assert "wind_forecast" not in document
    assert WindForecast.from_mission_document(document) is None
    assert document["sha256"] == "2cfb1374f87900e57846e345b8dae9a11531a65aed096b1ada261f580bd55f68"


@pytest.mark.parametrize(("field", "value", "message"), [
    ("schema_version", 2, "schema_version"),
    ("frame", "body_xy", "frame"),
    ("units", "knots", "units"),
    ("direction", "flow_from", "direction"),
    ("velocity_xy_mps", [2.5], "two components"),
    ("velocity_xy_mps", [float("nan"), -1.5], "finite"),
    ("uncertainty_mps", float("inf"), "finite"),
    ("uncertainty_mps", -0.75, "nonnegative"),
    ("issued_at_s", 1, "issued by designation"),
    ("valid_until_s", -1, "cover designation"),
    ("valid_from_s", 1, "cover designation"),
    ("source", " ", "source"),
])
def test_invalid_forecast_json_is_rejected(tmp_path, forecast_record, field, value, message):
    path = write_forecast(tmp_path / "forecast.json", {**forecast_record, field: value})

    with pytest.raises(ValueError, match=message):
        load_wind_forecast(path)


def test_cli_forecast_round_trip_and_replica_fingerprints(monkeypatch, tmp_path, forecast_record):
    from swarm_sim.trajectory2d import execution

    class ExecutionReached(Exception):
        pass

    def stop_after_export(*args, **kwargs):
        raise ExecutionReached

    monkeypatch.setattr(execution, "simulate", stop_after_export)
    script = Path(__file__).resolve().parents[1] / "examples" / "trajectory_3d.py"
    monkeypatch.syspath_prepend(str(script.parent))
    main = runpy.run_path(str(script))["main"]
    exports = []
    for label, record in (
        ("initial", forecast_record),
        ("changed", {**forecast_record, "velocity_xy_mps": [2.75, -1.5]}),
    ):
        output = tmp_path / label
        path = write_forecast(tmp_path / f"{label}.json", record)
        monkeypatch.setattr(sys, "argv", [
            str(script), "--no-gui", "--num-drones", "2", "--planning-mode", "replicated",
            "--wind-forecast", str(path), "--output", str(output),
        ])
        with pytest.raises(ExecutionReached):
            main()

        mission = json.loads((output / "mission.json").read_text(encoding="utf-8"))
        report = json.loads((output / "planning_report.json").read_text(encoding="utf-8"))
        fingerprint = mission.pop("sha256")
        canonical = json.dumps(mission, sort_keys=True, allow_nan=False).encode()
        assert fingerprint == hashlib.sha256(canonical).hexdigest()
        assert mission["status"] == "validated"
        assert mission["wind_forecast"] == record
        assert WindForecast.from_mission_document(mission) == load_wind_forecast(path)
        agreement = report["diagnostics"]["replicated_planning"]
        assert agreement["agreed"]
        assert [row["drone_id"] for row in agreement["replicas"]] == [0, 1]
        fingerprints = {row["sha256"] for row in agreement["replicas"]}
        assert len(fingerprints) == 1
        exports.append((fingerprint, fingerprints.pop(), mission["plans"]))

    assert exports[0][0] != exports[1][0]
    assert exports[0][1] != exports[1][1]
    assert exports[0][2] == exports[1][2]
