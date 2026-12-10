"""OpenRocket design file (.ork) describing the same rocket as the TOML file."""

import uuid
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

from acs5_aero.motor import Motor
from acs5_aero.rocket import FinSet, PointMass, Rocket

ORK_VERSION = "1.10"

_NOSE_SHAPES = {"cone": ("conical", 1.0), "ogive": ("ogive", 1.0), "vonkarman": ("haack", 0.0)}
# OpenRocket has only these surface finishes; the TOML roughness maps to the nearest one.
_FINISH_ROUGHNESS_M = {
    "rough": 500e-6,
    "roughunfinished": 250e-6,
    "unfinished": 150e-6,
    "normal": 60e-6,
    "smooth": 20e-6,
    "optimum": 5e-6,
    "polished": 2e-6,
    "finishpolished": 0.5e-6,
    "mirror": 0.0,
}
_MOUNT_WALL_M = 0.001
_SIM_TIME_STEP_S = 0.01


def _sub(parent: ET.Element, tag: str, text: object = None, **attrib: str) -> ET.Element:
    element = ET.SubElement(parent, tag, attrib)
    if text is not None:
        element.text = repr(text) if isinstance(text, float) else str(text)
    return element


def _axial(parent: ET.Element, method: str, offset: float) -> None:
    _sub(parent, "axialoffset", offset, method=method)
    _sub(parent, "position", offset, type=method)


def _material(parent: ET.Element, name: str, density: float) -> None:
    _sub(parent, "material", name, type="bulk", density=repr(density), group="Custom")


def _finish(roughness_m: float) -> str:
    return min(_FINISH_ROUGHNESS_M, key=lambda k: abs(_FINISH_ROUGHNESS_M[k] - roughness_m))


def _nose(parent: ET.Element, rocket: Rocket, finish: str) -> None:
    nose = rocket.nose
    shape, parameter = _NOSE_SHAPES[nose.shape]
    e = _sub(parent, "nosecone")
    _sub(e, "name", "nose")
    _sub(e, "finish", finish)
    _material(e, "nose", nose.density_kgm3)
    _sub(e, "length", nose.length_m)
    _sub(e, "thickness", nose.wall_thickness_m)
    _sub(e, "shape", shape)
    _sub(e, "shapeparameter", parameter)
    _sub(e, "aftradius", rocket.body_radius_m)
    for tag in ("aftshoulderradius", "aftshoulderlength", "aftshoulderthickness"):
        _sub(e, tag, 0.0)
    _sub(e, "aftshouldercapped", "false")
    _sub(e, "isflipped", "false")


def _fin_set(parent: ET.Element, name: str, fins: FinSet, rocket: Rocket, finish: str) -> None:
    e = _sub(parent, "trapezoidfinset")
    _sub(e, "name", name)
    _sub(e, "instancecount", fins.count)
    _sub(e, "fincount", fins.count)
    _sub(e, "radiusoffset", 0.0, method="surface")
    _sub(e, "angleoffset", 0.0, method="relative")
    _sub(e, "rotation", 0.0)
    _axial(e, "top", fins.x_root_le_m - rocket.nose.length_m)
    _sub(e, "finish", finish)
    _material(e, name, fins.density_kgm3)
    _sub(e, "thickness", fins.thickness_m)
    # OpenRocket lacks a rounded-LE/blunt-TE profile; its "rounded" also rounds the TE: CD ~0.02 lower.
    _sub(e, "crosssection", fins.leading_edge)
    _sub(e, "cant", 0.0)
    _sub(e, "filletradius", 0.0)
    _sub(e, "rootchord", fins.root_chord_m)
    _sub(e, "tipchord", fins.tip_chord_m)
    _sub(e, "sweeplength", fins.sweep_m)
    _sub(e, "height", fins.span_m)


def _mass_component(parent: ET.Element, pm: PointMass) -> None:
    radius = min(pm.width_m, pm.height_m) / 2 if pm.shape == "box" else pm.radius_m
    e = _sub(parent, "masscomponent")
    _sub(e, "name", pm.name)
    _axial(e, "absolute", pm.x_m - pm.length_m / 2)
    _sub(e, "packedlength", pm.length_m)
    _sub(e, "packedradius", radius)
    _sub(e, "radialposition", 0.0)
    _sub(e, "radialdirection", 0.0)
    _sub(e, "mass", pm.mass_kg)
    _sub(e, "masscomponenttype", "masscomponent")


def _motor_mount(parent: ET.Element, rocket: Rocket, motor: Motor, config_id: str) -> None:
    e = _sub(parent, "innertube")
    _sub(e, "name", "motor mount")
    _axial(e, "absolute", rocket.motor_x_aft_m - motor.length_m)
    # The airframe's motor mount is one of the TOML point masses; this tube only locates the motor.
    _material(e, "massless", 0.0)
    _sub(e, "length", motor.length_m)
    _sub(e, "radialposition", 0.0)
    _sub(e, "radialdirection", 0.0)
    _sub(e, "outerradius", motor.diameter_m / 2 + _MOUNT_WALL_M)
    _sub(e, "thickness", _MOUNT_WALL_M)
    _sub(e, "clusterconfiguration", "single")
    mount = _sub(e, "motormount")
    _sub(mount, "ignitionevent", "automatic")
    _sub(mount, "ignitiondelay", 0.0)
    _sub(mount, "overhang", 0.0)
    entry = _sub(mount, "motor", configid=config_id)
    _sub(entry, "type", "reload")
    _sub(entry, "designation", motor.designation)
    _sub(entry, "diameter", motor.diameter_m)
    _sub(entry, "length", motor.length_m)
    _sub(entry, "delay", "none")


def _simulation(parent: ET.Element, rocket: Rocket, config_id: str) -> None:
    sim = _sub(_sub(parent, "simulations"), "simulation", status="outdated")
    _sub(sim, "name", rocket.name)
    _sub(sim, "simulator", "RK4Simulator")
    _sub(sim, "calculator", "BarrowmanCalculator")
    c = _sub(sim, "conditions")
    _sub(c, "configid", config_id)
    _sub(c, "launchrodlength", rocket.launch.rail_length_m)
    _sub(c, "launchintowind", "true")
    _sub(c, "launchrodangle", 0.0)
    _sub(c, "launchroddirection", 90.0)
    _sub(c, "windaverage", 0.0)
    _sub(c, "windturbulence", 0.0)
    _sub(c, "winddirection", 0.0)
    _sub(c, "windmodeltype", "Average")
    _sub(c, "launchaltitude", rocket.launch.site_altitude_m)
    # At 45 deg latitude OpenRocket's gravity is the standard 9.806 m/s^2 this model uses.
    _sub(c, "launchlatitude", 45.0)
    _sub(c, "launchlongitude", 0.0)
    _sub(c, "geodeticmethod", "spherical")
    _sub(c, "atmosphere", model="isa")
    _sub(c, "timestep", _SIM_TIME_STEP_S)
    _sub(c, "maxtime", 1200.0)


def build_ork(rocket: Rocket, motor: Motor) -> ET.Element:
    """OpenRocket document tree of the rocket with its motor and one simulation."""
    config_id = str(uuid.uuid5(uuid.NAMESPACE_URL, f"acs5-aero:{rocket.name}:{motor.designation}"))
    finish = _finish(rocket.body.roughness_m)
    root = ET.Element("openrocket", version=ORK_VERSION, creator="acs5-aero")
    r = _sub(root, "rocket")
    _sub(r, "name", rocket.name)
    _axial(r, "absolute", 0.0)
    config = _sub(r, "motorconfiguration", configid=config_id, default="true")
    _sub(config, "stage", number="0", active="true")
    _sub(r, "referencetype", "maximum")

    stage = _sub(_sub(r, "subcomponents"), "stage")
    _sub(stage, "name", "sustainer")
    if rocket.mass_override is not None:
        _sub(stage, "overridemass", rocket.mass_override.dry_mass_kg)
        _sub(stage, "overridesubcomponentsmass", "true")
        _sub(stage, "overridecg", rocket.mass_override.dry_x_cg_m)
        _sub(stage, "overridesubcomponentscg", "true")
    parts = _sub(stage, "subcomponents")
    _nose(parts, rocket, finish)

    body = _sub(parts, "bodytube")
    _sub(body, "name", "body")
    _sub(body, "finish", finish)
    _material(body, "body", rocket.body.density_kgm3)
    _sub(body, "length", rocket.body.length_m)
    _sub(body, "thickness", rocket.body.wall_thickness_m)
    _sub(body, "radius", rocket.body_radius_m)
    inside = _sub(body, "subcomponents")
    _fin_set(inside, "canards", rocket.canards.fins, rocket, finish)
    _fin_set(inside, "tail", rocket.tail, rocket, finish)
    for pm in rocket.masses:
        _mass_component(inside, pm)
    _motor_mount(inside, rocket, motor, config_id)

    _simulation(root, rocket, config_id)
    return root


def write_ork(rocket: Rocket, motor: Motor, path: Path) -> None:
    """Write the rocket as an OpenRocket .ork file: a zip holding rocket.ork."""
    root = build_ork(rocket, motor)
    ET.indent(root)
    xml = ET.tostring(root, encoding="utf-8", xml_declaration=True)
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("rocket.ork", xml)
