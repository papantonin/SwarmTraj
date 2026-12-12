"""Run one independent fleet calculation per simulated aircraft."""

from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, replace
from multiprocessing import get_context
from os import getpid
from time import perf_counter

from .dynamics import Snapshot
from .planning import Config, Result, mission_document, plan_mission


@dataclass(frozen=True)
class _Replica:
    drone_id: int
    sha256: str
    process_id: int
    result: Result


def _plan_replica(drone_id, snapshots, config):
    # Every process receives the same complete designation snapshot and seed.
    result = plan_mission(snapshots, config)
    fingerprint = mission_document(result, config, snapshots)["sha256"]
    own_plans = tuple(plan for plan in result.plans if plan.drone_id == drone_id)
    if result.validated and len(own_plans) != 1:
        raise RuntimeError(f"Planning replica {drone_id} did not produce exactly one own plan")
    return _Replica(drone_id, fingerprint, getpid(), replace(
        result, plans=own_plans,
        diagnostics=result.diagnostics if drone_id == snapshots[0].drone_id else {},
    ))


def plan_replicated_mission(snapshots: tuple[Snapshot, ...], config: Config = Config(),
                            *, replica_workers: int | None = None) -> Result:
    """Run one complete calculation per aircraft, optionally bounding host concurrency."""
    from .native_planning import require_planner
    from .production import require_production

    if replica_workers is not None and (type(replica_workers) is not int or replica_workers < 1):
        raise ValueError("replica_workers must be a positive integer")
    require_production(config)
    require_planner()
    snapshots = tuple(sorted(snapshots, key=lambda snapshot: snapshot.drone_id))
    drone_ids = tuple(snapshot.drone_id for snapshot in snapshots)
    if not drone_ids:
        raise ValueError("at least one snapshot is required")
    if len(set(drone_ids)) != len(drone_ids):
        raise ValueError("drone IDs must be unique")
    config.require_aircraft_ids(drone_ids)

    started = perf_counter()
    worker_limit = min(replica_workers or len(drone_ids), len(drone_ids))
    replicas = []
    # Each batch has at most one task per spawned child. Close the pool before
    # the next batch to preserve process isolation without recycling workers.
    for start in range(0, len(drone_ids), worker_limit):
        batch = drone_ids[start:start + worker_limit]
        with ProcessPoolExecutor(max_workers=len(batch), mp_context=get_context("spawn"),
                                 max_tasks_per_child=1) as pool:
            pending = [pool.submit(_plan_replica, drone_id, snapshots, config) for drone_id in batch]
            replicas.extend(future.result() for future in pending)

    first = replicas[0]
    agreed = all(replica.sha256 == first.sha256 for replica in replicas)
    agreement = {
        "agreed": agreed,
        "replicas": [{"drone_id": replica.drone_id, "status": replica.result.status,
                      "sha256": replica.sha256} for replica in replicas],
    }
    timings = {
        "total_wall_s": perf_counter() - started,
        "replica_workers_requested": replica_workers,
        "replica_worker_limit": worker_limit,
        "replicas": [{"drone_id": replica.drone_id, "process_id": replica.process_id,
                      "planning_wall_s": replica.result.timings["total_wall_s"]} for replica in replicas],
    }
    if not agreed:
        return Result("planning_disagreement", "Planning replicas returned different mission fingerprints.",
                      diagnostics={"replicated_planning": agreement}, timings=timings)

    plans = tuple(plan for replica in replicas for plan in replica.result.plans) if first.result.validated else ()
    return replace(first.result, plans=plans,
                   diagnostics={**first.result.diagnostics, "replicated_planning": agreement},
                   timings={**first.result.timings, **timings})
