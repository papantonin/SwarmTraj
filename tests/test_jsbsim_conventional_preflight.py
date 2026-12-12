"""Exercise conventional replay preflight with real, locally constructed JSBSim models."""

from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
import re
import shutil
import xml.etree.ElementTree as ET

import pytest


ROOT = Path(__file__).resolve().parents[1]
MODEL = "aircraft/c172p/c172p.xml"
PROPULSION = "aircraft/c172p/replay-propulsion.xml"
ENGINE = "engine/eng_io320.xml"
THRUSTER = "engine/prop_75in2f.xml"


@pytest.fixture(scope="module")
def saved_mission(tmp_path_factory):
    pytest.importorskip("jsbsim")
    pytest.importorskip("swarm_sim._trajectory_native")
    with pytest.MonkeyPatch.context() as monkeypatch:
        monkeypatch.syspath_prepend(str(ROOT / "scripts"))
        import validate_jsbsim_replay as replay

        profile = replay.load_aircraft_profile(replay.PROFILE_PATH)
        document, _, _ = replay.demo_mission(profile)
        path = tmp_path_factory.mktemp("conventional-mission") / "mission.json"
        path.write_text(json.dumps(document))
        yield replay, profile, path


@pytest.mark.parametrize(
    ("fault", "expected_error"),
    [
        (None, None),
        ("omitted-propulsion", r"replay-propulsion"),
        ("omitted-engine", r"eng_io320"),
        ("omitted-thruster", r"prop_75in2f"),
        ("modified-thruster", r"asset hash mismatch.*prop_75in2f"),
        ("twin-engine", r"exactly one engine|single.engine|multi.engine"),
    ],
)
def test_conventional_model_preflight(saved_mission, tmp_path, capsys, fault, expected_error):
    import jsbsim

    replay, profile, mission = saved_mission
    stock = Path(jsbsim.get_default_root_dir())
    model_root = tmp_path / "model"
    for asset in (ENGINE, THRUSTER):
        destination = model_root / asset
        destination.parent.mkdir(exist_ok=True, parents=True)
        shutil.copyfile(stock / asset, destination)

    aircraft = ET.parse(stock / MODEL)
    propulsion = aircraft.getroot().find("propulsion")
    engine_count = 2 if fault == "twin-engine" else 1
    if engine_count == 2:
        propulsion.insert(1, deepcopy(propulsion.find("engine")))
    (model_root / PROPULSION).parent.mkdir(parents=True)
    ET.ElementTree(propulsion).write(model_root / PROPULSION)
    aircraft.getroot().remove(propulsion)
    ET.SubElement(aircraft.getroot(), "propulsion", file="replay-propulsion")
    aircraft.write(model_root / MODEL)

    # Verify the external propulsion fixture really loads, including the twin.
    fdm = jsbsim.FGFDMExec(str(model_root))
    fdm.set_debug_level(0)
    assert fdm.load_model("c172p")
    assert fdm.get_propulsion().get_num_engines() == engine_count

    assets = {asset: sha256((model_root / asset).read_bytes()).hexdigest()
              for asset in (MODEL, PROPULSION, ENGINE, THRUSTER)}
    if fault == "omitted-propulsion":
        del assets[PROPULSION]
    elif fault == "omitted-engine":
        del assets[ENGINE]
    elif fault == "omitted-thruster":
        del assets[THRUSTER]
    elif fault == "modified-thruster":
        with (model_root / THRUSTER).open("ab") as stream:
            stream.write(b"\n")
    bindings = tmp_path / "bindings.json"
    bindings.write_text(json.dumps({
        "schema": "swarmtraj-jsbsim-bindings-v1",
        "aircraft": [{
            "drone_id": 0, "profile_sha256": profile.sha256,
            "adapter": "conventional", "model": "c172p", "root": "model",
            "assets": assets, "settings": {},
        }],
    }))
    output = tmp_path / "replay"
    args = ["--mission", str(mission), "--bindings", str(bindings), "--output", str(output)]
    if expected_error is None:
        assert replay.main(args) == 0
        report = json.loads((output / "replay.json").read_text())
        assert report["execution_validated"]
        assert report["aircraft_bindings"][0]["assets"] == assets
    else:
        with pytest.raises(SystemExit) as exc:
            replay.main(args)
        assert exc.value.code == 2
        assert not output.exists()
        assert re.search(expected_error, capsys.readouterr().err)
