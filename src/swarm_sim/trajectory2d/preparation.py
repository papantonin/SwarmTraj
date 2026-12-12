"""In-flight preparation timeline on the designation-time mission clock.

An all-or-none simulated activation gate, not a real distributed commit protocol.
No telemetry is refreshed after designation. Aircraft follow the already-known
holding motion while plans are prepared before radio cutoff.
"""

from dataclasses import asdict, dataclass, replace
from time import perf_counter
import numpy as np

from .dynamics import propagate


@dataclass(frozen=True)
class Preparation:
    upload_delay_s: float = .25  # Shared link: sequential uploads in sorted ID order.
    acknowledgement_delay_s: float = .1
    guard_s: float = .5
    simulated_planning_s: float | None = None  # None uses measured wall time.
    missing_ack_ids: tuple[int, ...] = ()

    def __post_init__(self):
        values = [self.upload_delay_s, self.acknowledgement_delay_s, self.guard_s]
        if self.simulated_planning_s is not None:
            values.append(self.simulated_planning_s)
        if not np.all(np.isfinite(values)) or min(values) < 0:
            raise ValueError("preparation delays must be finite and nonnegative")
        if (len(set(self.missing_ack_ids)) != len(self.missing_ack_ids)
                or any(type(i) is not int or i < 0 for i in self.missing_ack_ids)):
            raise ValueError("missing acknowledgements require unique nonnegative IDs")


def readiness(snapshots, config, preparation, planning_s, *, replicated=False, plan_available=True):
    if not np.isfinite(planning_s) or planning_s < 0:
        raise ValueError("planning duration must be finite and nonnegative")
    snapshots = sorted(snapshots, key=lambda s: s.drone_id)
    if set(preparation.missing_ack_ids) - {s.drone_id for s in snapshots}:
        raise ValueError("unknown drone ID in missing acknowledgements")
    deadline = config.activation_time - config.clock_error - preparation.guard_s
    aircraft = []
    blockers = []
    ready_time_key = "agreement_at_s" if replicated else "uploaded_at_s"
    for index, snapshot in enumerate(snapshots):
        ready_at = planning_s if replicated else planning_s + (index + 1) * preparation.upload_delay_s
        if not plan_available:
            ready_at = None
        acknowledged = None if ready_at is None or snapshot.drone_id in preparation.missing_ack_ids else (
            ready_at + preparation.acknowledgement_delay_s)
        state = propagate(snapshot.state, snapshot.speed, 0., config.activation_time)
        aircraft.append({"drone_id": snapshot.drone_id, ready_time_key: ready_at,
                         "acknowledged_at_s": acknowledged,
                         "ready": acknowledged is not None and acknowledged <= deadline,
                         "predicted_activation_state": state.tolist(),
                         "predicted_activation_altitude_m": snapshot.altitude})
        if ready_at is None:
            cause = "plan_unavailable"
        elif acknowledged is None:
            cause = "missing_acknowledgement"
        elif acknowledged <= deadline:
            continue
        elif planning_s > deadline:
            cause = "planning_exceeded_ready_time"
        elif ready_at > deadline:
            cause = "upload_exceeded_ready_time"
        else:
            cause = "acknowledgement_exceeded_ready_time"
        blockers.append({"drone_id": snapshot.drone_id, "cause": cause,
                         "late_by_s": None if acknowledged is None else acknowledged - deadline})
    settings = asdict(preparation)
    if replicated:
        del settings["upload_delay_s"]
    mode = "in_flight_simulated_replicated" if replicated else "in_flight_simulated_all_or_none"
    upload_s = 0. if replicated else len(snapshots) * preparation.upload_delay_s
    return {"mode": mode, "activation_time_s": config.activation_time,
            "radio_cutoff_s": config.activation_time, "latest_ready_time_s": deadline,
            "clock_guard_s": config.clock_error, "settings": settings,
            "aircraft": aircraft, "all_ready": all(a["ready"] for a in aircraft),
            "timing_diagnostics": {
                "planning_budget_s": deadline - upload_s - preparation.acknowledgement_delay_s,
                "planning_duration_used_s": planning_s,
                "planning_duration_source": ("measured" if preparation.simulated_planning_s is None
                                             else "simulated"),
                "blockers": blockers,
            },
            "holding_motion_requires_full_horizon_validation": True,
            "live_network_or_distributed_commit": False}


def prepare_mission(snapshots, config, preparation=Preparation(), *, replicated=False, replica_workers=None):
    from .planning import plan_mission
    from .replicated import plan_replicated_mission

    snapshots = tuple(snapshots)
    if set(preparation.missing_ack_ids) - {s.drone_id for s in snapshots}:
        raise ValueError("unknown drone ID in missing acknowledgements")
    if replica_workers is not None and not replicated:
        raise ValueError("replica_workers requires replicated planning")
    started = perf_counter()
    planner = plan_replicated_mission if replicated else plan_mission
    options = {} if replica_workers is None else {"replica_workers": replica_workers}
    result = planner(snapshots, config, **options)
    measured = perf_counter() - started
    duration = measured if preparation.simulated_planning_s is None else preparation.simulated_planning_s
    gate = readiness(snapshots, config, preparation, duration,
                     replicated=replicated, plan_available=result.validated)
    gate["holding_motion_validated"] = result.validated
    gate["timing_diagnostics"]["planning_status"] = result.status
    # Real measured durations never enter the reproducible manifest. For a
    # deterministic experiment, use an explicitly simulated planning latency.
    deterministic = {k: v for k, v in gate.items() if k != "timing_diagnostics"}
    if preparation.simulated_planning_s is None:
        del deterministic["aircraft"]
    diagnostics = {**result.diagnostics, "preparation": deterministic}
    timings = {**result.timings, "preparation_timeline": gate, "planning_measured_wall_s": measured}
    if result.validated and not gate["all_ready"]:
        return replace(result, status="preparation_not_ready", plans=(),
                       reason=("No mission activation: every plan must be ready and acknowledged before the guarded activation time."
                               if replicated else
                               "No mission activation: every plan must be loaded and acknowledged before the guarded activation time."),
                       diagnostics=diagnostics, timings=timings)
    return replace(result, diagnostics=diagnostics, timings=timings)
