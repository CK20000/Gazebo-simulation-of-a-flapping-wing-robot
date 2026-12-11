#!/usr/bin/env python3
"""Writes the two model.sdf files (Gazebo Classic and Gazebo Harmonic) from one source of truth.

The source of truth is the physics library: `ornithopter_cli params` prints the mass properties,
the joint data and the default value of every plugin parameter.  This tool

  1. reads that dump (file given with --dump, or produced by running the tool given with --cli),
  2. keeps the links, joints, frames and meshes of models/bird2/model.sdf as they are,
  3. rewrites the inertials, the joint limits / dynamics and the <plugin> blocks, and switches
     off self-collision between the moving surfaces (wings, tail halves),
  4. writes  models/bird2/model.sdf        (four Gazebo Classic model plugins)
     and     ros2/models/bird2/model.sdf   (four gz-sim systems for Gazebo Harmonic).

Running it again on its own output changes nothing.

    python tools/generate_models.py --cli build/core/ornithopter_cli.exe
"""

from __future__ import annotations

import argparse
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
CLASSIC_SDF = REPO_ROOT / "models" / "bird2" / "model.sdf"
HARMONIC_SDF = REPO_ROOT / "ros2" / "models" / "bird2" / "model.sdf"
DUMP_COPY = REPO_ROOT / "docs" / "provenance" / "params_dump.txt"

MODEL_NAMESPACE = "bird2"

# plugin section of the dump -> (Classic plugin name, Classic library, namespace element,
#                               Harmonic library, Harmonic system class)
PLUGINS = [
    ("flapping", "flapping_controller_plugin", "libflapping_controller.so", "namespace_model",
     "bird2_flapping_controller_system", "bird2_gz::FlappingControllerSystem"),
    ("pitch", "pitching_controller_plugin", "libpitching_controller.so", "namespace_model1",
     "bird2_pitching_controller_system", "bird2_gz::PitchingControllerSystem"),
    ("roll", "rolling_controller_plugin", "librolling_controller.so", "namespace_model2",
     "bird2_rolling_controller_system", "bird2_gz::RollingControllerSystem"),
    ("aero", "lift_drag_plugin", "liblift_drag_plugin.so", "namespace_model3",
     "bird2_lift_drag_system", "bird2_gz::LiftDragSystem"),
]

# Log files written by the plugins (relative paths end up in the working directory of the
# simulator: ~/.ros with roslaunch, the launch directory with ros2 launch).
SDF_OVERRIDES = {
    ("aero", "wingbeat_csv"): "bird2_wingbeats.csv",
    ("flapping", "torque_trace_csv"): "bird2_torque_trace.csv",
}

INERTIAL_NOTES = {
    "dummy": "fuselage, gears, battery and components; wings and tail carry their own mass again, "
             "and the centre of mass sits ahead of the neutral point (see docs/model_changes.md)",
    "wing": "CAD mass restored (the original file had 2e-06 kg here and the mass lumped into dummy)",
    "tail": "CAD mass restored (the original file had 5e-07 kg here and the mass lumped into dummy)",
}


def parse_dump(text: str) -> dict[str, list[tuple[str, str, str]]]:
    """Sections of the parameter dump: name -> list of (key, value, comment)."""
    sections: dict[str, list[tuple[str, str, str]]] = {}
    current = None
    for raw_line in text.splitlines():
        line = raw_line.rstrip()
        if not line:
            continue
        if line.startswith("[") and line.endswith("]"):
            current = line[1:-1]
            sections[current] = []
            continue
        if current is None or " = " not in line:
            continue
        key, rest = line.split(" = ", 1)
        value, _, comment = rest.partition("   # ")
        sections[current].append((key.strip(), value.strip(), comment.strip()))
    return sections


def as_map(entries: list[tuple[str, str, str]]) -> dict[str, str]:
    return {key: value for key, value, _ in entries}


def child(parent: ET.Element, tag: str) -> ET.Element:
    found = parent.find(tag)
    if found is None:
        raise SystemExit(f"model.sdf: <{parent.tag}> has no <{tag}>")
    return found


def set_child_text(parent: ET.Element, tag: str, text: str, first: bool = False) -> None:
    found = parent.find(tag)
    if found is None:
        found = ET.Element(tag)
        if first:
            parent.insert(0, found)
        else:
            parent.append(found)
    found.text = text


def set_inertial_note(inertial: ET.Element, note: str) -> None:
    """Replaces the comment inside <inertial> (or adds one after <pose>)."""
    for node in list(inertial):
        if node.tag is ET.Comment:
            inertial.remove(node)
    inertial.insert(1, ET.Comment(note))


def update_model(model: ET.Element, model_data: dict[str, str]) -> None:
    links = {link.get("name"): link for link in model.findall("link")}
    joints = {joint.get("name"): joint for joint in model.findall("joint")}

    # ---- body link ------------------------------------------------------------------------------
    body = links[model_data["body_link"]]
    inertial = child(body, "inertial")
    com = model_data["body_com"].split()
    child(inertial, "pose").text = f"{com[0]} {com[1]} {com[2]} 0 -0 0"
    child(inertial, "mass").text = model_data["body_mass"]
    ixx, iyy, izz, ixy, ixz, iyz = model_data["body_inertia"].split()
    inertia = child(inertial, "inertia")
    for tag, value in (("ixx", ixx), ("ixy", ixy), ("ixz", ixz), ("iyy", iyy), ("iyz", iyz), ("izz", izz)):
        child(inertia, tag).text = value
    set_inertial_note(inertial, INERTIAL_NOTES["dummy"])

    # ---- moving links and their joints ------------------------------------------------------------
    joint_names = sorted({key.split(".")[1] for key in model_data if key.startswith("hinge.")})
    for joint_name in joint_names:
        prefix = f"hinge.{joint_name}."
        link_name = model_data[prefix + "link"]
        if joint_name not in joints or link_name not in links:
            raise SystemExit(f"model.sdf has no joint {joint_name} / link {link_name}")

        inertial = child(links[link_name], "inertial")
        child(inertial, "mass").text = model_data[prefix + "mass"]
        sdf_com = [float(value) for value in child(inertial, "pose").text.split()[:3]]
        core_com = [float(value) for value in model_data[prefix + "com"].split()]
        if max(abs(a - b) for a, b in zip(sdf_com, core_com)) > 1e-6:
            raise SystemExit(f"centre of mass of {link_name} differs between model.sdf and the library")
        is_wing = float(model_data[prefix + "mass"]) > 0.01
        set_inertial_note(inertial, INERTIAL_NOTES["wing" if is_wing else "tail"])

        # The surfaces are now moved by joint torques, so a contact between two parts of the bird
        # would act as a brake (the original SetPosition call simply overrode it).  Wings and tail
        # halves still collide with the ground; they no longer collide with each other.
        self_collide = links[link_name].find("self_collide")
        if self_collide is not None:
            self_collide.text = "0"

        axis = child(joints[joint_name], "axis")
        sdf_axis = [float(value) for value in child(axis, "xyz").text.split()]
        core_axis = [float(value) for value in model_data[prefix + "axis"].split()]
        if max(abs(a - b) for a, b in zip(sdf_axis, core_axis)) > 1e-9:
            raise SystemExit(f"axis of {joint_name} differs between model.sdf and the library")
        limit = child(axis, "limit")
        child(limit, "lower").text = model_data[prefix + "lower"]
        child(limit, "upper").text = model_data[prefix + "upper"]
        child(limit, "effort").text = model_data[prefix + "effort"]      # was 0: no joint torque could act
        child(limit, "velocity").text = model_data[prefix + "velocity"]  # was 0
        dynamics = axis.find("dynamics")
        if dynamics is None:
            dynamics = ET.SubElement(axis, "dynamics")
        set_child_text(dynamics, "damping", model_data[prefix + "damping"], first=True)

    for plugin in model.findall("plugin"):
        model.remove(plugin)


def plugin_block(section: str, entries: list[tuple[str, str, str]], opening_tag: str, namespace_element: str) -> str:
    lines = [f"    {opening_tag}", f"      <{namespace_element}>{MODEL_NAMESPACE}</{namespace_element}>"]
    for key, value, comment in entries:
        value = SDF_OVERRIDES.get((section, key), value)
        note = f"  <!-- {comment} -->" if comment else ""
        lines.append(f"      <{key}>{value}</{key}>{note}")
    lines.append("    </plugin>")
    return "\n".join(lines)


def serialise(tree: ET.ElementTree, plugin_text: str, banner: str) -> str:
    ET.indent(tree, space="  ")
    body = ET.tostring(tree.getroot(), encoding="unicode")
    closing = body.rindex("</model>")
    body = body[:closing].rstrip() + "\n" + plugin_text + "\n  " + body[closing:]
    return f'<?xml version="1.0" encoding="utf-8"?>\n<!-- {banner} -->\n{body}\n'


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--cli", type=Path, help="path to the built ornithopter_cli executable")
    source.add_argument("--dump", type=Path, help="file with the output of `ornithopter_cli params`")
    arguments = parser.parse_args()

    if arguments.cli is not None:
        dump_text = subprocess.run([str(arguments.cli), "params"], check=True, capture_output=True, text=True).stdout
    else:
        dump_text = arguments.dump.read_text(encoding="utf-8")
    sections = parse_dump(dump_text)
    for needed in ("aero", "flapping", "pitch", "roll", "model"):
        if needed not in sections:
            raise SystemExit(f"parameter dump has no [{needed}] section")
    model_data = as_map(sections["model"])

    xml_parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    tree = ET.parse(CLASSIC_SDF, parser=xml_parser)
    model = child(tree.getroot(), "model")
    update_model(model, model_data)

    classic_plugins = "\n".join(
        plugin_block(section, sections[section], f'<plugin name="{name}" filename="{library}">', namespace_element)
        for section, name, library, namespace_element, _, _ in PLUGINS
    )
    harmonic_plugins = "\n".join(
        plugin_block(section, sections[section], f'<plugin filename="{library}" name="{system}">', namespace_element)
        for section, _, _, namespace_element, library, system in PLUGINS
    )
    banner = ("bird2 ornithopter - {target}.  Inertials, joint limits and plugin parameters are written by "
              "tools/generate_models.py from the physics library; edit there, or edit here and expect "
              "tools/check_consistency.py to report the difference.")

    classic_text = serialise(tree, classic_plugins, banner.format(target="Gazebo Classic 11 model plugins"))
    harmonic_text = serialise(tree, harmonic_plugins, banner.format(target="Gazebo Harmonic (gz-sim 8) systems"))
    for path, text in ((CLASSIC_SDF, classic_text), (HARMONIC_SDF, harmonic_text)):
        ET.fromstring(text.encode("utf-8"))  # must be well-formed
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8")
        print("written:", path)
    DUMP_COPY.parent.mkdir(parents=True, exist_ok=True)
    DUMP_COPY.write_text(dump_text, encoding="utf-8")
    print("written:", DUMP_COPY)
    print(f"total mass {model_data['total_mass']} kg, body {model_data['body_mass']} kg, "
          f"centre of mass {model_data['centre_of_mass']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
