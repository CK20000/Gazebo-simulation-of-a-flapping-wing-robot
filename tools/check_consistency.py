#!/usr/bin/env python3
"""Static consistency check of the package - for the parts that cannot be run here (ROS 1 + Gazebo
Classic wrappers, ROS 2 + Gazebo Harmonic port).

    python tools/check_consistency.py --dump docs/provenance/params_dump.txt
    python tools/check_consistency.py --cli build/core/ornithopter_cli.exe

It checks, without ROS or Gazebo:
  * every XML / SDF / launch file is well formed;
  * both model.sdf files agree with the physics library (masses, centre of mass, joint axes and
    limits) and with each other; joint effort / velocity limits are not zero;
  * every <plugin> names a library that CMake builds, and (Harmonic) a system class that the
    source registers; every plugin parameter in SDF is known to the library and has its value;
  * link and joint names used by the wrappers exist in the models;
  * the Classic plugins and the Harmonic systems use the same topics with matching message types;
    the ROS 2 bridge covers them in the right direction; the control panels only use those topics;
  * files named in CMake, launch files and install rules exist;
  * every Harmonic world has the 1 ms step, the world name the launch file and the panel expect,
    models that exist, and a chase camera rig that names a built and registered system.

Exit code 0 = no problem found.  It cannot prove that the wrappers compile against the real ROS /
Gazebo headers (tools/stub_compile.py does a syntax check against stub headers).
"""

from __future__ import annotations

import argparse
import re
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent

CLASSIC_SDF = REPO_ROOT / "models" / "bird2" / "model.sdf"
HARMONIC_SDF = REPO_ROOT / "ros2" / "models" / "bird2" / "model.sdf"
BRIDGE_YAML = REPO_ROOT / "ros2" / "config" / "bridge.yaml"

# section of the parameter dump for every plugin
CLASSIC_PLUGINS = {
    "libflapping_controller.so": ("flapping", "namespace_model", "src/flapping_controller.cpp"),
    "libpitching_controller.so": ("pitch", "namespace_model1", "src/pitching_controller.cpp"),
    "librolling_controller.so": ("roll", "namespace_model2", "src/rolling_controller.cpp"),
    "liblift_drag_plugin.so": ("aero", "namespace_model3", "src/lift_drag_plugin.cpp"),
}
HARMONIC_PLUGINS = {
    "bird2_flapping_controller_system": ("flapping", "namespace_model", "ros2/src/flapping_controller_system.cpp"),
    "bird2_pitching_controller_system": ("pitch", "namespace_model1", "ros2/src/pitching_controller_system.cpp"),
    "bird2_rolling_controller_system": ("roll", "namespace_model2", "ros2/src/rolling_controller_system.cpp"),
    "bird2_lift_drag_system": ("aero", "namespace_model3", "ros2/src/lift_drag_system.cpp"),
}
# Harmonic system named in the world files (ros2/worlds): moves the rig the Gazebo camera follows
CHASE_CAMERA_LIBRARY = "bird2_chase_camera_system"
CHASE_CAMERA_SOURCE = "ros2/src/chase_camera_system.cpp"
CHASE_CAMERA_SWITCH = "BIRD2_CHASE_CAMERA"  # environment variable set by the launch argument "chase"
# SDF elements read by the wrappers themselves (not library parameters)
WRAPPER_ELEMENTS = {"publish_rate", "body_link", "left_wing_joint", "right_wing_joint", "left_tail_joint",
                    "right_tail_joint"}
# parameters whose SDF value intentionally differs from the library default (log file names)
FREE_VALUE_PARAMETERS = {"wingbeat_csv", "torque_trace_csv", "drive_wingbeat_csv"}

# equivalent message types: ROS 1 C++, gz-transport, ROS 2 interface
TYPE_FAMILIES = {
    "float": ("std_msgs::Float32", "Float", "std_msgs/msg/Float32"),
    "bool": ("std_msgs::Bool", "Boolean", "std_msgs/msg/Bool"),
    "vector3": ("geometry_msgs::Vector3", "Vector3d", "geometry_msgs/msg/Vector3"),
    "array": ("std_msgs::Float64MultiArray", "Double_V", None),  # between plugins only, not bridged
}
INTERNAL_TOPICS = {"wingbeat"}

problems: list[str] = []
notes: list[str] = []


def problem(text: str) -> None:
    problems.append(text)


def read(relative: str) -> str:
    path = REPO_ROOT / relative
    if not path.is_file():
        problem(f"missing file: {relative}")
        return ""
    return path.read_text(encoding="utf-8")


def family_of(type_name: str, column: int) -> str | None:
    for family, names in TYPE_FAMILIES.items():
        if names[column] == type_name:
            return family
    return None


# ------------------------------------------------------------------------------------------ parameter dump

def parse_dump(text: str) -> dict[str, dict[str, str]]:
    sections: dict[str, dict[str, str]] = {}
    current = None
    for raw_line in text.splitlines():
        line = raw_line.rstrip()
        if line.startswith("[") and line.endswith("]"):
            current = line[1:-1]
            sections[current] = {}
        elif current is not None and " = " in line:
            key, rest = line.split(" = ", 1)
            sections[current][key.strip()] = rest.partition("   # ")[0].strip()
    return sections


def same_value(a: str, b: str) -> bool:
    """Equal as text, or equal as numbers / vectors within formatting precision."""
    if a.strip() == b.strip():
        return True
    try:
        left = [float(token) for token in a.split()]
        right = [float(token) for token in b.split()]
    except ValueError:
        return False
    if len(left) != len(right) or not left:
        return False
    return all(abs(x - y) <= 1e-9 * max(1.0, abs(x), abs(y)) for x, y in zip(left, right))


# ------------------------------------------------------------------------------------------------ XML files

def check_well_formed() -> None:
    for relative in ("package.xml", "models/bird2/model.sdf", "models/bird2/model.config",
                     "ros2/models/bird2/model.sdf", "ros2/models/bird2/model.config", "worlds/simple.world",
                     "ros2/worlds/simple.sdf", "ros2/worlds/flight_field.sdf",
                     "ros2/models/flight_field/model.sdf", "ros2/models/flight_field/model.config",
                     "launch/simple.launch", "src/test1.ui"):
        path = REPO_ROOT / relative
        if not path.is_file():
            problem(f"missing file: {relative}")
            continue
        try:
            ET.parse(path)
        except ET.ParseError as error:
            problem(f"{relative} is not well-formed XML: {error}")


# ---------------------------------------------------------------------------------------------- model files

def numbers(text: str | None) -> list[float]:
    return [float(token) for token in (text or "").split()]


def check_model(path: Path, sections: dict[str, dict[str, str]], plugin_table: dict, label: str) -> dict:
    """Checks one model.sdf against the library; returns {plugin filename: {param: value}}."""
    result: dict[str, dict[str, str]] = {}
    if not path.is_file():
        problem(f"missing file: {path.relative_to(REPO_ROOT)}")
        return result
    model = ET.parse(path).getroot().find("model")
    if model is None:
        problem(f"{label}: no <model>")
        return result
    data = sections["model"]
    links = {link.get("name"): link for link in model.findall("link")}
    joints = {joint.get("name"): joint for joint in model.findall("joint")}

    # body
    body = links.get(data["body_link"])
    if body is None:
        problem(f"{label}: body link {data['body_link']} not found")
    else:
        inertial = body.find("inertial")
        if not same_value(inertial.findtext("mass"), data["body_mass"]):
            problem(f"{label}: mass of {data['body_link']} is {inertial.findtext('mass')}, library has {data['body_mass']}")
        if not same_value(" ".join(inertial.findtext("pose").split()[:3]), data["body_com"]):
            problem(f"{label}: centre of mass of {data['body_link']} differs from the library ({data['body_com']})")

    total_mass = sum(float(link.find("inertial").findtext("mass")) for link in links.values())
    if abs(total_mass - float(data["total_mass"])) > 1e-9:
        problem(f"{label}: total mass {total_mass} differs from the library ({data['total_mass']})")

    # joints and moving links
    hinge_names = sorted({key.split(".")[1] for key in data if key.startswith("hinge.")})
    for joint_name in hinge_names:
        prefix = f"hinge.{joint_name}."
        joint = joints.get(joint_name)
        link = links.get(data[prefix + "link"])
        if joint is None or link is None:
            problem(f"{label}: joint {joint_name} or link {data[prefix + 'link']} not found")
            continue
        if joint.findtext("child") != data[prefix + "link"] or joint.findtext("parent") != data["body_link"]:
            problem(f"{label}: joint {joint_name} does not connect {data['body_link']} to {data[prefix + 'link']}")
        if not same_value(" ".join(joint.findtext("pose").split()[:3]), data[prefix + "position"]):
            problem(f"{label}: position of {joint_name} differs from the library")
        axis = joint.find("axis")
        if not same_value(axis.findtext("xyz"), data[prefix + "axis"]):
            problem(f"{label}: axis of {joint_name} differs from the library")
        limit = axis.find("limit")
        for tag in ("lower", "upper", "effort", "velocity"):
            if not same_value(limit.findtext(tag), data[prefix + tag]):
                problem(f"{label}: {joint_name} <{tag}> is {limit.findtext(tag)}, library has {data[prefix + tag]}")
        if float(limit.findtext("effort")) == 0.0 or float(limit.findtext("velocity")) == 0.0:
            problem(f"{label}: {joint_name} has a zero effort or velocity limit (no torque could move it)")
        damping = axis.findtext("dynamics/damping")
        if damping is None or not same_value(damping, data[prefix + "damping"]):
            problem(f"{label}: damping of {joint_name} differs from the library")
        inertial = link.find("inertial")
        if not same_value(inertial.findtext("mass"), data[prefix + "mass"]):
            problem(f"{label}: mass of {link.get('name')} is {inertial.findtext('mass')}, library has {data[prefix + 'mass']}")
        if not same_value(" ".join(inertial.findtext("pose").split()[:3]), data[prefix + "com"]):
            problem(f"{label}: centre of mass of {link.get('name')} differs from the library")

    # plugins
    seen = set()
    for plugin in model.findall("plugin"):
        filename = plugin.get("filename", "")
        seen.add(filename)
        if filename not in plugin_table:
            problem(f"{label}: unexpected plugin {filename}")
            continue
        section, namespace_element, _ = plugin_table[filename]
        known = sections[section]
        values: dict[str, str] = {}
        if plugin.find(namespace_element) is None:
            problem(f"{label}: plugin {filename} has no <{namespace_element}>")
        for element in plugin:
            if not isinstance(element.tag, str) or element.tag == namespace_element:
                continue
            if element.tag in WRAPPER_ELEMENTS:
                continue
            if element.tag not in known:
                problem(f"{label}: plugin {filename} has unknown parameter <{element.tag}>")
                continue
            values[element.tag] = (element.text or "").strip()
            if element.tag not in FREE_VALUE_PARAMETERS and not same_value(values[element.tag], known[element.tag]):
                problem(f"{label}: {filename} <{element.tag}> = {values[element.tag]!r}, "
                        f"library default is {known[element.tag]!r}")
        result[filename] = values
    for filename in plugin_table:
        if filename not in seen:
            problem(f"{label}: plugin {filename} is missing")
    return result


def check_models(sections: dict[str, dict[str, str]]) -> None:
    classic = check_model(CLASSIC_SDF, sections, CLASSIC_PLUGINS, "Classic model.sdf")
    harmonic = check_model(HARMONIC_SDF, sections, HARMONIC_PLUGINS, "Harmonic model.sdf")
    # the same parameters in both variants
    for (classic_name, (section, _, _)), harmonic_name in zip(CLASSIC_PLUGINS.items(), HARMONIC_PLUGINS):
        if classic.get(classic_name) != harmonic.get(harmonic_name):
            problem(f"plugin parameters of [{section}] differ between the Classic and the Harmonic model")

    # links, joints and meshes identical in both files (everything except the plugins)
    def skeleton(path: Path) -> str:
        if not path.is_file():
            return ""
        model = ET.parse(path).getroot().find("model")
        for plugin in model.findall("plugin"):
            model.remove(plugin)
        return re.sub(r"\s+", " ", ET.tostring(model, encoding="unicode"))

    if skeleton(CLASSIC_SDF) != skeleton(HARMONIC_SDF):
        problem("links / joints of the Classic and the Harmonic model.sdf differ")

    for mesh in re.findall(r"model://bird2/(meshes/[\w.]+)", read("models/bird2/model.sdf")):
        if not (REPO_ROOT / "models" / "bird2" / mesh).is_file():
            problem(f"mesh not found: models/bird2/{mesh}")


# ------------------------------------------------------------------------------------------------- CMake

def check_cmake() -> None:
    cmake = read("CMakeLists.txt")
    core_cmake = read("core/CMakeLists.txt")
    for library in CLASSIC_PLUGINS:
        target = library[len("lib"):-len(".so")]
        if not re.search(rf"add_library\({target} SHARED", cmake):
            problem(f"CMakeLists.txt does not build the Classic plugin {target}")
    if "bird2_${system}_system" not in cmake:
        problem("CMakeLists.txt does not build the Harmonic systems as bird2_<name>_system")
    listed = re.search(r"foreach\(system ([\w ]+)\)", cmake)
    systems = listed.group(1).split() if listed else []
    for library in HARMONIC_PLUGINS:
        name = library[len("bird2_"):-len("_system")]
        if name not in systems:
            problem(f"CMakeLists.txt does not build the Harmonic system {library}")
        if not (REPO_ROOT / "ros2" / "src" / f"{name}_system.cpp").is_file():
            problem(f"missing source ros2/src/{name}_system.cpp")

    # every source file named in the CMake files exists
    for text, base in ((cmake, REPO_ROOT), (core_cmake, REPO_ROOT / "core")):
        for source in re.findall(r"(?<![\w/${}.])((?:src|tests|tools|include|ros2)/[\w/]+\.(?:cpp|h|hh|hpp))", text):
            if not (base / source).is_file():
                problem(f"CMake names a file that does not exist: {(base / source).relative_to(REPO_ROOT)}")
    for source in re.findall(r"\$\{PROJECT_SOURCE_DIR\}/((?:gui|src)/[\w/]+\.(?:cpp|h|ui))", cmake):
        if not (REPO_ROOT / source).is_file():
            problem(f"CMake names a control panel file that does not exist: {source}")
    for source in re.findall(r"bird2_add_panel\(\w+ ([\w/.]+)\)", cmake):
        if not (REPO_ROOT / source).is_file():
            problem(f"CMake names a control panel transport that does not exist: {source}")
    for hook in re.findall(r"ros2/hooks/[\w.]+", cmake):
        if not (REPO_ROOT / hook).is_file():
            problem(f"CMake names a hook that does not exist: {hook}")
    for directory in ("ros2/launch", "ros2/config", "ros2/worlds", "ros2/models", "models/bird2/meshes", "launch",
                      "worlds", "models"):
        if not (REPO_ROOT / directory).is_dir():
            problem(f"install rule names a missing directory: {directory}")

    # every test suite registered with CTest exists in the test sources, and the other way round
    registered = re.search(r"foreach\(suite ([\w\s]+)\)", core_cmake)
    registered_suites = set(registered.group(1).split()) if registered else set()
    written_suites = set()
    for test_file in (REPO_ROOT / "core" / "tests").glob("test_*.cpp"):
        written_suites.update(re.findall(r"TEST_CASE\((\w+),", test_file.read_text(encoding="utf-8")))
        if f"tests/{test_file.name}" not in core_cmake:
            problem(f"core/CMakeLists.txt does not compile tests/{test_file.name}")
    if registered_suites != written_suites:
        problem(f"CTest suites {sorted(registered_suites)} differ from the suites in the sources {sorted(written_suites)}")


# ------------------------------------------------------------------------------------------- system names

def check_harmonic_registration() -> None:
    if not HARMONIC_SDF.is_file():
        return
    model = ET.parse(HARMONIC_SDF).getroot().find("model")
    for plugin in model.findall("plugin"):
        filename = plugin.get("filename", "")
        if filename not in HARMONIC_PLUGINS:
            continue
        source = read(HARMONIC_PLUGINS[filename][2])
        class_name = plugin.get("name", "")
        if f'GZ_ADD_PLUGIN_ALIAS({class_name}, "{class_name}")' not in source:
            problem(f"{HARMONIC_PLUGINS[filename][2]} does not register the system {class_name} named in the model")
        if not re.search(rf"GZ_ADD_PLUGIN\({re.escape(class_name)},\s*gz::sim::System", source):
            problem(f"{HARMONIC_PLUGINS[filename][2]} has no GZ_ADD_PLUGIN for {class_name}")


def check_names_used_by_wrappers(sections: dict[str, dict[str, str]]) -> None:
    """Namespace elements read by the wrappers are the ones written in the models."""
    for table in (CLASSIC_PLUGINS, HARMONIC_PLUGINS):
        for _, (section, namespace_element, source_name) in table.items():
            source = read(source_name)
            if f'"{namespace_element}"' not in source:
                problem(f"{source_name} does not read <{namespace_element}>")
    data = sections["model"]
    core_text = read("core/src/bird2.cpp") + read("core/include/ornithopter/bird2.hpp")
    for name in [data["body_link"]] + [key.split(".")[1] for key in data if key.endswith(".link")] + \
                [value for key, value in data.items() if key.endswith(".link")]:
        if f'"{name}"' not in core_text:
            problem(f"name {name} not found in the library's model description")


# --------------------------------------------------------------------------------------------------- topics

def classic_topics() -> dict[str, tuple[str, str]]:
    """topic -> (direction seen from the simulator: 'in' / 'out', type family) for the Classic plugins."""
    topics: dict[str, tuple[str, str]] = {}
    for source_name in ("src/lift_drag_plugin.cpp", "src/flapping_controller.cpp", "src/tail_axis_plugin.cpp"):
        source = read(source_name)
        for type_name, topic in re.findall(
                r'advertise<([\w:]+)>\(\s*bird2::topicName\(model_namespace, "(\w+)"\)', source):
            add_topic(topics, topic, "out", family_of(type_name, 0), source_name, type_name)
        for topic, callback in re.findall(
                r'subscribe\(bird2::topicName\(model_namespace, "(\w+)"\), \d+,\s*&\w+::(\w+)', source):
            signature = re.search(rf"void \w+::{callback}\(const ([\w:]+)::ConstPtr", source)
            type_name = signature.group(1) if signature else "?"
            add_topic(topics, topic, "in", family_of(type_name, 0), source_name, type_name)
    for source_name in ("src/pitching_controller.cpp", "src/rolling_controller.cpp"):
        add_axis_topics(topics, read(source_name), source_name)
    return topics


def harmonic_topics() -> dict[str, tuple[str, str]]:
    topics: dict[str, tuple[str, str]] = {}
    for source_name in ("ros2/src/lift_drag_system.cpp", "ros2/src/flapping_controller_system.cpp",
                        "ros2/include/bird2/tail_axis_system.hh"):
        source = read(source_name)
        for type_name, topic in re.findall(
                r'Advertise<gz::msgs::(\w+)>\(\s*topicName\(model_namespace, "(\w+)"\)\)', source):
            add_topic(topics, topic, "out", family_of(type_name, 1), source_name, type_name)
        for topic, callback in re.findall(
                r'Subscribe\(topicName\(model_namespace, "(\w+)"\),\s*&\w+::(\w+)', source):
            signature = re.search(rf"void \w+::{callback}\(const gz::msgs::(\w+) &", source)
            type_name = signature.group(1) if signature else "?"
            add_topic(topics, topic, "in", family_of(type_name, 1), source_name, type_name)
    for source_name in ("ros2/src/pitching_controller_system.cpp", "ros2/src/rolling_controller_system.cpp"):
        add_axis_topics(topics, read(source_name), source_name)
    return topics


def add_topic(topics: dict, topic: str, direction: str, family: str | None, source_name: str, type_name: str) -> None:
    if family is None:
        problem(f"{source_name}: topic {topic} uses a message type the checker does not know ({type_name})")
        return
    if topic in INTERNAL_TOPICS:
        direction = "internal"  # published by one plugin and read by another
    if topic in topics and topics[topic] != (direction, family):
        problem(f"{source_name}: topic {topic} is used as {direction}/{family} but elsewhere as {topics[topic]}")
    topics[topic] = (direction, family)


def add_axis_topics(topics: dict, source: str, source_name: str) -> None:
    """Topics of the pitch / roll wrappers, which are set in their Setup() function (all Float)."""
    for kind, direction in (("stick", "in"), ("setpoint", "in"), ("deflection", "out")):
        match = re.search(rf'setup\.{kind}_topic = "(\w+)"', source)
        if match is None:
            problem(f"{source_name}: no {kind}_topic")
        else:
            add_topic(topics, match.group(1), direction, "float", source_name, "Float")


def parse_bridge() -> list[dict[str, str]]:
    entries: list[dict[str, str]] = []
    for line in read("ros2/config/bridge.yaml").splitlines():
        stripped = line.strip()
        if not stripped or stripped.startswith("#"):
            continue
        if stripped.startswith("- "):
            entries.append({})
            stripped = stripped[2:]
        if ":" in stripped and entries:
            key, value = stripped.split(":", 1)
            entries[-1][key.strip()] = value.strip().strip('"')
    return entries


def check_topics() -> None:
    classic = classic_topics()
    harmonic = harmonic_topics()
    for topic in sorted(set(classic) | set(harmonic)):
        if topic not in classic:
            problem(f"topic {topic} exists in the Harmonic systems but not in the Classic plugins")
        elif topic not in harmonic:
            problem(f"topic {topic} exists in the Classic plugins but not in the Harmonic systems")
        elif classic[topic] != harmonic[topic]:
            problem(f"topic {topic}: Classic uses {classic[topic]}, Harmonic uses {harmonic[topic]}")
    notes.append(f"{len(classic)} topics in the Classic plugins, {len(harmonic)} in the Harmonic systems")

    # bridge: every Harmonic topic (except the plugin-to-plugin ones) once, right types and direction
    bridged = {}
    for entry in parse_bridge():
        ros_topic = entry.get("ros_topic_name", "")
        if ros_topic == "/clock":
            continue
        if ros_topic != entry.get("gz_topic_name"):
            problem(f"bridge.yaml: {ros_topic} is bridged to a different gz topic name")
        name = ros_topic.rsplit("/", 1)[-1]
        if not ros_topic.startswith("/bird2/"):
            problem(f"bridge.yaml: unexpected topic {ros_topic}")
        if name in bridged:
            problem(f"bridge.yaml: {ros_topic} appears twice")
        bridged[name] = entry
    for topic, (direction, family) in harmonic.items():
        if topic in INTERNAL_TOPICS:
            if topic in bridged:
                problem(f"bridge.yaml: {topic} is a plugin-to-plugin topic and has no ROS 2 type")
            continue
        entry = bridged.get(topic)
        if entry is None:
            problem(f"bridge.yaml: topic {topic} of the Harmonic systems is not bridged")
            continue
        _, gz_name, ros2_name = TYPE_FAMILIES[family]
        if entry.get("gz_type_name") != f"gz.msgs.{gz_name}" or entry.get("ros_type_name") != ros2_name:
            problem(f"bridge.yaml: {topic} has types {entry.get('ros_type_name')} / {entry.get('gz_type_name')}, "
                    f"expected {ros2_name} / gz.msgs.{gz_name}")
        expected_direction = "ROS_TO_GZ" if direction == "in" else "GZ_TO_ROS"
        if entry.get("direction") != expected_direction:
            problem(f"bridge.yaml: {topic} should be bridged {expected_direction}")
    for topic in bridged:
        if topic not in harmonic:
            problem(f"bridge.yaml: {topic} is bridged but no Harmonic system uses it")

    # control panels: both transports use the same topics and slots; they publish only what a
    # plugin listens to and subscribe only to what a plugin publishes, with the matching types
    panel_use = {}
    for source_name in ("src/flight_controller_gui.cpp", "ros2/src/flight_controller_gui_ros2.cpp"):
        source = read(source_name)
        published = re.findall(r'advertise(Float|Bool)\("/bird2/(\w+)"\)', source)
        subscribed = re.findall(r'subscribe(Float|Vector)\("/bird2/(\w+)", "(\w+)"\)', source)
        if not published or not subscribed:
            problem(f"{source_name}: no advertiseFloat / subscribeFloat ... lines found")
        for kind, topic in published:
            family = {"Float": "float", "Bool": "bool"}[kind]
            if topic not in harmonic or harmonic[topic][0] != "in":
                problem(f"{source_name}: publishes /bird2/{topic}, which no plugin subscribes to")
            elif harmonic[topic][1] != family:
                problem(f"{source_name}: publishes /bird2/{topic} as {kind}, the plugins expect {harmonic[topic][1]}")
        for kind, topic, _slot in subscribed:
            family = {"Float": "float", "Vector": "vector3"}[kind]
            if topic not in harmonic or harmonic[topic][0] != "out":
                problem(f"{source_name}: subscribes to /bird2/{topic}, which no plugin publishes")
            elif harmonic[topic][1] != family:
                problem(f"{source_name}: subscribes to /bird2/{topic} as {kind}, the plugins publish {harmonic[topic][1]}")
        panel_use[source_name] = (sorted(published), sorted(subscribed))
    if len(set(map(str, panel_use.values()))) != 1:
        problem("the ROS 1 and the ROS 2 control panel use different topics or slots")
    unused = sorted(topic for topic, (direction, _) in harmonic.items()
                    if direction == "out" and topic not in INTERNAL_TOPICS
                    and all(topic != entry[1] for entry in next(iter(panel_use.values()))[1]))
    if unused:
        notes.append("telemetry topics the control panel does not show: " + ", ".join(unused))
    notes.append(f"{len(bridged)} topics in the ROS 2 bridge")


# ----------------------------------------------------------------------------------------- control panel

def check_panel() -> None:
    """The Qt panel cannot be compiled here; this checks what can be checked by reading:
    the names used by the window exist in the layout with a class that has the members called,
    and the slots and signals the transports name exist in the window."""
    layout_path = REPO_ROOT / "src" / "test1.ui"
    try:
        layout = ET.parse(layout_path).getroot()
    except (OSError, ET.ParseError) as error:
        problem(f"src/test1.ui cannot be read: {error}")
        return
    classes: dict[str, str] = {}
    for element in layout.iter():
        if element.tag in ("widget", "layout", "spacer") and element.get("name"):
            if element.get("name") in classes:
                problem(f"src/test1.ui: the name {element.get('name')} is used twice")
            classes[element.get("name")] = element.get("class", element.tag)
    for box in layout.iter("layout"):
        stretch = box.get("stretch")
        if stretch is not None and len(stretch.split(",")) != len(box.findall("item")):
            problem(f"src/test1.ui: layout {box.get('name')} has {len(box.findall('item'))} items but stretch={stretch}")

    window = read("gui/panel_window.cpp")
    window_header = read("gui/panel_window.h")
    instruments = read("gui/panel_instruments.h")
    if '#include "ui_test1.h"' not in window:
        problem("gui/panel_window.cpp does not include ui_test1.h (the header uic makes from src/test1.ui)")
    if "AUTOUIC ON" not in read("CMakeLists.txt") or "AUTOUIC_SEARCH_PATHS" not in read("CMakeLists.txt"):
        problem("CMakeLists.txt does not run uic on src/test1.ui (AUTOUIC with the search path src)")

    # promoted widgets: the class is declared in the header the layout names
    custom_classes = {}
    for custom in layout.iter("customwidget"):
        name = custom.findtext("class")
        header = custom.findtext("header")
        custom_classes[name] = header
        if header == "panel_instruments.h" and not re.search(rf"class {name} : public {custom.findtext('extends')}\b", instruments):
            problem(f"src/test1.ui promotes to {name}, which gui/panel_instruments.h does not declare as a "
                    f"{custom.findtext('extends')}")
    for name, cls in classes.items():
        if not cls.startswith("Q") and cls not in custom_classes and cls != "spacer":
            problem(f"src/test1.ui: {name} has the class {cls}, which is not listed under customwidgets")

    # names the window uses, and the members it calls on the painted widgets
    for name in sorted(set(re.findall(r"ui->(\w+)", window))):
        if name not in classes and name != "setupUi":
            problem(f"gui/panel_window.cpp uses ui->{name}, which src/test1.ui does not have")
    for name, member in sorted(set(re.findall(r"ui->(\w+)->(\w+)\(", window))):
        cls = classes.get(name)
        if custom_classes.get(cls) != "panel_instruments.h":
            continue
        body = re.search(rf"class {cls} : public \w+\s*\{{(.*?)\n\}};", instruments, re.S)
        if body is None or not re.search(rf"\b{member}\(", body.group(1)):
            problem(f"gui/panel_window.cpp calls ui->{name}->{member}(), which {cls} does not declare")
    for name, signal in sorted(set(re.findall(r"connect\(ui->(\w+), &(\w+)::\w+", window))):
        cls = classes.get(name, "")
        if signal == cls or signal in ("QPushButton", "QAbstractButton") and cls in ("QPushButton", "QToolButton", "ColorButton"):
            continue
        problem(f"gui/panel_window.cpp connects ui->{name} as a {signal}, the layout says {cls}")

    # what the transports expect from the window
    for source_name in ("src/flight_controller_gui.cpp", "ros2/src/flight_controller_gui_ros2.cpp", "gui/standalone_main.cpp"):
        source = read(source_name)
        for kind, slot in set(re.findall(r'subscribe(Float|Vector)\("/bird2/\w+", "(\w+)"\)', source)):
            arguments = 1 if kind == "Float" else 3
            declaration = re.search(rf"void {slot}\(([^)]*)\);", window_header)
            if declaration is None:
                problem(f"{source_name}: the window has no slot {slot}")
            elif declaration.group(1).count("double") != arguments:
                problem(f"{source_name}: slot {slot} is fed {arguments} number(s) but takes ({declaration.group(1)})")
        for member in set(re.findall(r"&PanelWindow::(\w+)", source)) | set(re.findall(r"window_->(\w+)\(", source)):
            if not re.search(rf"void {member}\(", window_header):
                problem(f"{source_name}: the window has no signal or slot {member}")
    notes.append(f"control panel layout: {len(classes)} named objects, {len(custom_classes)} promoted classes")


# ------------------------------------------------------------------------------------------------- launch

def check_world_contents(world: ET.Element, label: str, launch: str) -> None:
    """Models a Harmonic world includes, and its chase camera rig (ros2/src/chase_camera_system.cpp)."""
    bird_names = set()
    for include in world.findall("include"):
        uri = include.findtext("uri", "")
        if not uri.startswith("model://"):
            problem(f"{label}: include {uri} is not a model:// address")
            continue
        model_name = uri[len("model://"):]
        model_dir = REPO_ROOT / "ros2" / "models" / model_name
        if not (model_dir / "model.sdf").is_file() or not (model_dir / "model.config").is_file():
            problem(f"{label} includes {uri}, but ros2/models/{model_name} has no model.sdf / model.config")
            continue
        if model_name == "bird2":
            bird_names.add(include.findtext("name", "bird2"))
        for texture in re.findall(r"<albedo_map>([^<]+)</albedo_map>", (model_dir / "model.sdf").read_text(encoding="utf-8")):
            if not (model_dir / texture).is_file():
                problem(f"ros2/models/{model_name}/model.sdf names a texture that does not exist: {texture}")

    cmake = read("CMakeLists.txt")
    listed = re.search(r"foreach\(system ([\w ]+)\)", cmake)
    built = {f"bird2_{name}_system" for name in listed.group(1).split()} if listed else set()
    rigs = 0
    for model in world.findall("model"):
        for plugin in model.findall("plugin"):
            filename = plugin.get("filename", "")
            class_name = plugin.get("name", "")
            if filename != CHASE_CAMERA_LIBRARY:
                problem(f"{label}: model {model.get('name')} names the plugin {filename}, which the checker does not know")
                continue
            rigs += 1
            source = read(CHASE_CAMERA_SOURCE)
            if filename not in built:
                problem(f"{label} names {filename}, which CMakeLists.txt does not build")
            if f'GZ_ADD_PLUGIN_ALIAS({class_name}, "{class_name}")' not in source or \
                    not re.search(rf"GZ_ADD_PLUGIN\({re.escape(class_name)},\s*gz::sim::System", source):
                problem(f"{CHASE_CAMERA_SOURCE} does not register the system {class_name} named in {label}")
            if model.findtext("static") != "true":
                problem(f"{label}: the camera rig {model.get('name')} must be a static model (physics must not move it)")
            if not model.findall("link"):
                problem(f"{label}: the camera rig {model.get('name')} needs a link (a model without links is not loaded)")
            if plugin.findtext("target", "bird2") not in bird_names:
                problem(f"{label}: the chase camera follows {plugin.findtext('target', 'bird2')}, which the world does not include")
            for element in plugin:
                if f'"{element.tag}"' not in source:
                    problem(f"{label}: <{element.tag}> is not read by {CHASE_CAMERA_SOURCE}")
            if CHASE_CAMERA_SWITCH not in source or CHASE_CAMERA_SWITCH not in launch:
                problem(f"the launch argument chase and {CHASE_CAMERA_SOURCE} do not use the same switch {CHASE_CAMERA_SWITCH}")
    if rigs > 1:
        problem(f"{label} has {rigs} chase camera rigs; the Gazebo window can follow one")


def check_launch_and_worlds() -> None:
    launch = read("ros2/launch/bird2.launch.py")
    for relative in re.findall(r'os\.path\.join\(package_share, "(\w+)", "([\w.]+)"\)', launch):
        if not (REPO_ROOT / "ros2" / relative[0] / relative[1]).is_file():
            problem(f"bird2.launch.py names a file that is not installed: {'/'.join(relative)}")
    default_world = re.search(r'DeclareLaunchArgument\(\s*"world",\s*default_value="([\w.]+)"', launch)
    if default_world is None:
        problem("bird2.launch.py has no world argument with a default world file")
    elif not (REPO_ROOT / "ros2" / "worlds" / default_world.group(1)).is_file():
        problem(f"bird2.launch.py starts a world that does not exist: ros2/worlds/{default_world.group(1)}")
    gui = read("ros2/src/flight_controller_gui_ros2.cpp")
    world_paths = sorted((REPO_ROOT / "ros2" / "worlds").glob("*.sdf"))
    if not world_paths:
        problem("ros2/worlds holds no world file")
    for world_path in world_paths:
        label = f"ros2/worlds/{world_path.name}"
        try:
            world = ET.parse(world_path).getroot().find("world")
        except ET.ParseError as error:
            problem(f"{label} is not well-formed XML: {error}")
            continue
        if world is None:
            problem(f"{label} has no <world>")
            continue
        world_name = world.get("name")
        if f"/world/{world_name}/control@ros_gz_interfaces/srv/ControlWorld" not in launch:
            problem(f"bird2.launch.py does not bridge the control service of the world in {label}")
        if f'declare_parameter<std::string>("world_name", "{world_name}")' not in gui:
            problem(f"the ROS 2 control panel does not default to the world name of {label}")
        if world.find("include/uri") is None or world.find("include/uri").text != "model://bird2":
            problem(f"{label} does not include model://bird2 (as its first include)")
        step = world.findtext("physics/max_step_size")
        if step is None or float(step) > 0.001:
            problem(f"{label}: the physics step must be 1 ms or smaller")
        check_world_contents(world, label, launch)
    notes.append(f"{len(world_paths)} Harmonic worlds: " + ", ".join(path.name for path in world_paths))
    if 'executable="flight_simulator_gui"' not in launch or "bird2_add_panel(flight_simulator_gui" not in read("CMakeLists.txt"):
        problem("launch file and CMake disagree about the control panel executable")
    classic_world = REPO_ROOT / "worlds" / "simple.world"
    if classic_world.is_file():
        world = ET.parse(classic_world).getroot().find("world")
        step = world.findtext("physics/max_step_size")
        if step is None or float(step) > 0.001:
            problem("worlds/simple.world: the physics step must be 1 ms or smaller")
    ros1_launch = read("launch/simple.launch")
    if "$(find bird2)/worlds/simple.world" not in ros1_launch:
        problem("launch/simple.launch does not start worlds/simple.world of package bird2")
    package = ET.parse(REPO_ROOT / "package.xml").getroot()
    if package.findtext("name") != "bird2":
        problem("package.xml: the package must be called bird2 (launch files and model paths use the name)")
    if "/home/" in read("CMakeLists.txt"):
        problem("CMakeLists.txt contains a hard-coded home directory")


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

    checks = (
        ("XML files are well formed", check_well_formed),
        ("model.sdf files agree with the library and with each other", lambda: check_models(sections)),
        ("CMake targets, sources and test suites", check_cmake),
        ("Harmonic systems are registered under the names used in the model", check_harmonic_registration),
        ("names used by the wrappers exist", lambda: check_names_used_by_wrappers(sections)),
        ("topics: Classic = Harmonic = bridge = control panels", check_topics),
        ("control panel: layout, window and transports agree", check_panel),
        ("launch files and worlds", check_launch_and_worlds),
    )
    failed = 0
    for title, check in checks:
        before = len(problems)
        check()
        found = len(problems) - before
        failed += 1 if found else 0
        print(f"[{'FAIL' if found else ' OK '}] {title}")
        for text in problems[before:]:
            print("        - " + text)
    for text in notes:
        print("note: " + text)
    print(f"SUMMARY checks={len(checks)} failed={failed} problems={len(problems)}")
    return 0 if not problems else 1


if __name__ == "__main__":
    sys.exit(main())
