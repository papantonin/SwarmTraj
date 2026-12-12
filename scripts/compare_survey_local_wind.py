"""Compare baseline and local wind correction on one archived C172P survey leg.

Start a fresh plant for each case and mode. The local estimator starts at zero
and filters idealized own-aircraft velocity and attitude measurements with a
1.5 s time constant. The estimated wind and archived ground velocity set the
stock heading hold's crab angle. Altitude hold and trim throttle stay in use.
Airspeed demand is logged against the illustrative profile bounds and actual
airspeed. The stock setup has no active speed loop, so it can miss the schedule
even when the demand fits the profile. The original replay thresholds apply.
"""

import argparse
import json
from pathlib import Path

from replay_survey_reference import WindCase, replay_one


def compare(plan_path, *, aircraft_id=1):
    """Keep all six one-aircraft records, including rejected runs."""
    cases = {
        "nominal": WindCase(),
        "steady_head_discrepancy": WindCase(north_m_s=-2.),
        "steady_cross_discrepancy": WindCase(east_m_s=4.),
    }
    results = {
        name: {
            mode: replay_one(plan_path, wind, aircraft_id=aircraft_id, local_wind=enabled)
            for mode, enabled in (("baseline", False), ("local_wind", True))
        }
        for name, wind in cases.items()
    }
    runs = [run for pair in results.values() for run in pair.values()]
    hashes = {(run["plan_sha256"], run.get("reference_sha256")) for run in runs}
    matching = len(hashes) == 1 and all(next(iter(hashes)))
    if not matching or any(run["status"] == "technical_failure" for run in runs):
        status = "technical_failure"
    else:
        status = "passed" if all(run["status"] == "passed" for run in runs) else "failed"
    return {
        "schema": "swarmtraj-single-survey-local-wind-comparison-v1",
        "status": status,
        "matching_plan_hashes": matching,
        "cases": results,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True, help="New JSON evidence file")
    parser.add_argument("--aircraft-id", type=int, choices=(1, 2), default=1)
    args = parser.parse_args(argv)
    if args.output.exists() or args.output.resolve() == args.plan.resolve():
        parser.error("--output must be a new file")
    report = compare(args.plan, aircraft_id=args.aircraft_id)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, allow_nan=False, indent=2)
        stream.write("\n")
    return {"passed": 0, "failed": 1, "technical_failure": 2}[report["status"]]


if __name__ == "__main__":
    raise SystemExit(main())
