"""Replicas independently reproduce a joint plan and block divergent results."""

from dataclasses import replace
import json
import os
from pathlib import Path
import runpy
import sys

import pytest

from swarm_sim.trajectory2d import Config, plan_mission, plan_replicated_mission, separate_loiter_snapshot
from swarm_sim.trajectory2d import replicated
from swarm_sim.trajectory2d.planning import mission_document
from swarm_sim.trajectory2d.replicated import _plan_replica


def test_replicas_in_distinct_processes_reproduce_the_native_fleet_plan():
    snapshots = tuple(replace(s, altitude=80.) for s in separate_loiter_snapshot()[:2])
    config = Config(candidates=3, attempts=8)
    native = plan_mission(snapshots, config)
    result = plan_replicated_mission(snapshots[::-1], config)

    assert result.validated and native.validated
    assert result.minimum_distance_lower_bound == native.minimum_distance_lower_bound
    assert [plan.to_dict() for plan in result.plans] == [plan.to_dict() for plan in native.plans]
    assert all(not plan.flight_states.flags.writeable for plan in result.plans)
    assert all(not plan.flight_controls.flags.writeable for plan in result.plans)
    fingerprint = mission_document(native, config, snapshots)["sha256"]
    agreement = result.diagnostics["replicated_planning"]
    assert agreement == {"agreed": True, "replicas": [
        {"drone_id": drone_id, "status": "validated", "sha256": fingerprint} for drone_id in (0, 1)
    ]}
    process_ids = {row["process_id"] for row in result.timings["replicas"]}
    assert len(process_ids) == 2 and os.getpid() not in process_ids


def _replica_with_different_seed(drone_id, snapshots, config):
    if drone_id == 1:
        config = replace(config, seed=config.seed + 1)
    return _plan_replica(drone_id, snapshots, config)


def test_replica_cap_preserves_cli_mission_and_own_payloads(monkeypatch, tmp_path):
    import swarm_sim.trajectory2d.execution as execution

    class ExecutionReached(Exception):
        pass

    def stop_after_export(*args, **kwargs):
        raise ExecutionReached

    monkeypatch.setattr(execution, "simulate", stop_after_export)
    script = Path(__file__).resolve().parents[1] / "examples" / "trajectory_2d.py"
    main = runpy.run_path(str(script))["main"]
    exports = []
    for label, flags, expected_limit in (("default", [], 2), ("capped", ["--replica-workers", "1"], 1)):
        output = tmp_path / label
        monkeypatch.setattr(sys, "argv", [str(script), "--no-gui", "--num-drones", "2",
                                        "--prepare-in-flight", "--activation-time", "10",
                                        "--planning-latency", "1", "--output", str(output), *flags])
        with pytest.raises(ExecutionReached):
            main()

        report = json.loads((output / "planning_report.json").read_text())
        assert report["timings"]["replica_worker_limit"] == expected_limit
        assert report["timings"]["replica_workers_requested"] == (1 if flags else None)
        assert len({row["process_id"] for row in report["timings"]["replicas"]}) == 2
        assert report["diagnostics"]["replicated_planning"]["agreed"]
        mission = json.loads((output / "mission.json").read_text())
        payloads = [json.loads(path.read_text()) for path in sorted(output.glob("drone_*.json"))]
        assert len(payloads) == 2
        for plan, payload in zip(mission["plans"], payloads, strict=True):
            assert payload.keys() == {"schema", "mission_sha256", "config", "plan"}
            assert payload["plan"] == plan
            assert payload["mission_sha256"] == mission["sha256"]
        exports.append((mission, payloads))
    assert exports[0] == exports[1]


def test_replica_disagreement_blocks_cli_execution_and_own_payloads(monkeypatch, tmp_path):
    import swarm_sim.trajectory2d.execution as execution

    monkeypatch.setattr(replicated, "_plan_replica", _replica_with_different_seed)
    monkeypatch.setattr(execution, "simulate", lambda *a, **kw: pytest.fail("divergent mission must not execute"))
    script = Path(__file__).resolve().parents[1] / "examples" / "trajectory_2d.py"
    main = runpy.run_path(str(script))["main"]
    monkeypatch.setattr(sys, "argv", [str(script), "--no-gui", "--num-drones", "2",
                                    "--prepare-in-flight", "--activation-time", "10",
                                    "--planning-latency", "1", "--output", str(tmp_path)])
    assert main() == 2

    report = json.loads((tmp_path / "planning_report.json").read_text())
    assert report["status"] == "planning_disagreement"
    agreement = report["diagnostics"]["replicated_planning"]
    assert not agreement["agreed"] and len({row["sha256"] for row in agreement["replicas"]}) == 2
    gate = report["timings"]["preparation_timeline"]
    assert not gate["all_ready"]
    assert all(row["agreement_at_s"] is None and row["acknowledged_at_s"] is None for row in gate["aircraft"])
    timing = gate["timing_diagnostics"]
    assert timing["planning_status"] == "planning_disagreement"
    assert timing["planning_budget_s"] == pytest.approx(9.25)
    assert timing["blockers"] == [
        {"drone_id": drone_id, "cause": "plan_unavailable", "late_by_s": None} for drone_id in (0, 1)
    ]
    assert not (tmp_path / "report.json").exists()
    assert not list(tmp_path.glob("drone_*.json"))
