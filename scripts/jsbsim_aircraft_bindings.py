"""Explicit, hash-verified model and adapter selection for replay archives."""

from dataclasses import dataclass
import hashlib
import json
import os
from pathlib import Path
import re
import xml.etree.ElementTree as ET


SCHEMA = "swarmtraj-jsbsim-bindings-v1"

# File-backed elements handled by JSBSim 1.3.3's FGModelLoader. Unknown
# file-bearing elements require an explicit resolution rule before onboarding.
LOCAL_XML_ELEMENTS = {
    "aerodynamics", "atmosphere", "autopilot", "buoyant_forces",
    "external_reactions", "flight_control", "ground_reactions", "input",
    "mass_balance", "metrics", "output", "planet",
}


@dataclass(frozen=True)
class AircraftBinding:
    drone_id: int
    profile_sha256: str
    adapter: str
    model: str
    root: Path
    assets: dict
    settings: dict

    def record(self):
        return {"drone_id": self.drone_id, "profile_sha256": self.profile_sha256,
                "adapter": self.adapter, "model": self.model, "assets": self.assets,
                "settings": self.settings}


def asset_path(root, filename):
    relative = Path(filename)
    path = (root / relative).resolve()
    if relative.is_absolute() or ".." in relative.parts or not path.is_relative_to(root):
        raise ValueError(f"model asset must be inside the model root: {filename}")
    if not path.is_file():
        raise ValueError(f"JSBSim model asset is missing or not a regular file: {filename}")
    return path


class ModelXML(ET.TreeBuilder):
    def doctype(self, name, public_id, system_id):
        raise ValueError("DOCTYPE is unsupported in JSBSim model assets")


def fingerprint_model(root, model, declared=None):
    """Resolve and hash the model XML closure before giving the model to JSBSim."""
    root = root.resolve()
    if not isinstance(model, str) or not re.fullmatch(r"[A-Za-z0-9_-]+", model):
        raise ValueError(f"invalid JSBSim model name: {model!r}")
    aircraft = Path("aircraft") / model
    active = set()
    verified = {}

    def resolve_reference(tag, reference, source):
        name = Path(reference)
        if (not name.parts or name.is_absolute() or ".." in name.parts or reference.endswith("/")
                or any(char in reference for char in "\\:\x00")):
            raise ValueError(f"unsupported JSBSim file reference {reference!r} in {source}")
        if not reference.endswith(".xml"):
            name = Path(f"{reference}.xml")
        # Match the first existing path in the loader's search order. In
        # particular, an undeclared local file can shadow a declared global one.
        if tag in {"engine", "thruster", "propulsion"}:
            directories = ("Engines", "engine") if os.name == "nt" else ("Engines", "engines", "Engine", "engine")
            locations = [aircraft / directory for directory in directories] + [Path("engine")]
            if tag == "propulsion":
                locations.insert(0, aircraft)
        elif tag == "system":
            locations = [aircraft, aircraft / "Systems"]
            if os.name != "nt":
                locations.append(aircraft / "systems")
            locations.append(Path("systems"))
        elif tag in LOCAL_XML_ELEMENTS:
            locations = [aircraft]
        else:
            raise ValueError(f"unsupported JSBSim file reference on <{tag}> in {source}")
        for directory in locations:
            candidate = directory / name
            if (root / candidate).exists():
                return candidate.as_posix()
        raise ValueError(f"unresolved JSBSim file reference {reference!r} in {source}")

    def visit(filename):
        if filename in active:
            raise ValueError(f"cyclic JSBSim file reference: {filename}")
        if filename in verified:
            return
        if declared is not None and filename not in declared:
            raise ValueError(f"undeclared JSBSim model asset: {filename}")
        content = asset_path(root, filename).read_bytes()
        digest = hashlib.sha256(content).hexdigest()
        if declared is not None and digest != declared[filename]:
            raise ValueError(f"model asset hash mismatch: {filename}")
        try:
            document = ET.fromstring(content, parser=ET.XMLParser(target=ModelXML()))
        except (ET.ParseError, ValueError, LookupError) as error:
            raise ValueError(f"invalid JSBSim model XML {filename}: {error}") from error
        active.add(filename)
        for element in document.iter():
            if element.tag == "child" or element.tag.startswith("{"):
                raise ValueError(f"unsupported JSBSim model element <{element.tag}> in {filename}")
            if "file" in element.attrib:
                visit(resolve_reference(element.tag, element.attrib["file"], filename))
        active.remove(filename)
        verified[filename] = digest

    visit((aircraft / f"{model}.xml").as_posix())
    return dict(sorted(verified.items()))


def load_bindings(path, stock_root, profiles_by_id, adapters):
    document = json.loads(path.read_text())
    if (not isinstance(document, dict) or set(document) != {"schema", "aircraft"}
            or document["schema"] != SCHEMA or not isinstance(document["aircraft"], list)):
        raise ValueError("invalid JSBSim bindings document")
    result = {}
    for row in document["aircraft"]:
        if (not isinstance(row, dict)
                or set(row) != {"drone_id", "profile_sha256", "adapter", "model", "root", "assets", "settings"}):
            raise ValueError("invalid JSBSim aircraft binding fields")
        identifier = row["drone_id"]
        if type(identifier) is not int or identifier not in profiles_by_id or identifier in result:
            raise ValueError("JSBSim bindings require unique aircraft IDs from the mission")
        if row["profile_sha256"] != profiles_by_id[identifier].sha256:
            raise ValueError(f"aircraft {identifier} JSBSim binding has a different planning profile")
        model, adapter = row["model"], row["adapter"]
        if not isinstance(model, str) or not re.fullmatch(r"[A-Za-z0-9_-]+", model):
            raise ValueError(f"aircraft {identifier} has an invalid JSBSim model name")
        if not isinstance(adapter, str) or adapter not in adapters:
            raise ValueError(f"aircraft {identifier} has an unknown JSBSim adapter")
        if row["root"] is not None and not isinstance(row["root"], str):
            raise ValueError("model root must be a path or null")
        root = stock_root if row["root"] is None else path.parent / row["root"]
        root = root.resolve()
        assets = row["assets"]
        if not isinstance(assets, dict) or f"aircraft/{model}/{model}.xml" not in assets:
            raise ValueError(f"aircraft {identifier} must fingerprint its main JSBSim XML")
        model_assets = fingerprint_model(root, model, declared=assets)
        for filename in sorted(assets.keys() - model_assets.keys()):
            actual = hashlib.sha256(asset_path(root, filename).read_bytes()).hexdigest()
            if actual != assets[filename]:
                raise ValueError(f"model asset hash mismatch: {filename}")
        if not isinstance(row["settings"], dict):
            raise ValueError(f"aircraft {identifier} adapter settings must be an object")
        result[identifier] = AircraftBinding(identifier, row["profile_sha256"], adapter, model, root, assets,
                                             row["settings"])
    if set(result) != set(profiles_by_id):
        raise ValueError("JSBSim bindings must cover every aircraft in the mission")
    return result


def make_aircraft_factory(factories):
    """Route own plans by ID after every required factory has been declared."""
    def make_aircraft(jsbsim, root, plan, config):
        try:
            factory = factories[plan.drone_id]
        except KeyError as error:
            raise ValueError(f"aircraft {plan.drone_id} has no JSBSim replay adapter") from error
        return factory(jsbsim, root, plan, config)

    return make_aircraft
