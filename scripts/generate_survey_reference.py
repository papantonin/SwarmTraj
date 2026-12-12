"""Export a civilian parallel survey reference for simulation replay."""

import argparse
from pathlib import Path

from swarm_sim.trajectory2d.aircraft_profiles import load_aircraft_profile
from swarm_sim.trajectory2d.survey_reference import (
    DEFAULT_FORECAST,
    generate_survey_reference,
    write_survey_reference,
)
from swarm_sim.trajectory2d.wind_forecast import load_wind_forecast


PROFILE_PATH = Path(__file__).resolve().parents[1] / "examples/aircraft/c172p_jsbsim_approx.json"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--wind-forecast", type=Path, help="Frozen t=0 forecast (default: 2 m/s east)")
    parser.add_argument("--output", type=Path, required=True, help="Canonical survey reference JSON")
    parser.add_argument("--bend", action="store_true", help="Include a shallow bank pulse in both strips")
    args = parser.parse_args()
    try:
        forecast = DEFAULT_FORECAST if args.wind_forecast is None else load_wind_forecast(args.wind_forecast)
        profile = load_aircraft_profile(PROFILE_PATH)
        record = generate_survey_reference(forecast, profile, bend=args.bend)
        write_survey_reference(args.output, record)
    except (OSError, ValueError, RuntimeError) as exc:
        parser.exit(1, f"{parser.prog}: {exc}\n")


if __name__ == "__main__":
    main()
