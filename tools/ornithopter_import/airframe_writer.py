"""mapping (reviewed) + model -> airframe.json (docs/airframe_format.md).

Frames: every airframe link frame is the joint frame of its revolute joint (the hinge passes through the
link origin), or the model's link frame for the body and fixed links.  Inertials and planforms are expressed
in those frames.  Links the mapping calls 'mechanism' or 'ignore' are kept for their mass but frozen
(fixed joint): the drive model of the simulator moves the wings itself.
"""
from __future__ import annotations

import copy
import json
import math
from pathlib import Path

import numpy as np

from .analyze import joint_frame, link_points_model, planform
from .model_io import Model, invert, matrix_rpy

ROOT = Path(__file__).resolve().parents[2]
TEMPLATE = ROOT / "airframes" / "bird2" / "airframe.json"
G = 9.81


def _rel(parent: np.ndarray, child: np.ndarray) -> tuple[list, list]:
    t = invert(parent) @ child
    return [round(float(v), 7) for v in t[:3, 3]], [round(float(v), 7) for v in matrix_rpy(t[:3, :3])]


def _inertia_dict(i: np.ndarray) -> dict:
    return {"ixx": float(f"{i[0, 0]:.6g}"), "iyy": float(f"{i[1, 1]:.6g}"), "izz": float(f"{i[2, 2]:.6g}"),
            "ixy": float(f"{i[0, 1]:.6g}"), "ixz": float(f"{i[0, 2]:.6g}"), "iyz": float(f"{i[1, 2]:.6g}")}


def _axis_inertia(link: dict, axis: np.ndarray) -> float:
    i = link["inertia"]
    m = np.array([[i["ixx"], i["ixy"], i["ixz"]], [i["ixy"], i["iyy"], i["iyz"]], [i["ixz"], i["iyz"], i["izz"]]])
    com = np.array(link["com"])
    a = axis / np.linalg.norm(axis)
    d2 = float(np.dot(com, com) - np.dot(com, a) ** 2)
    return float(a @ m @ a + link["mass"] * d2)


def build_airframe(model: Model, mapping: dict) -> tuple[dict, list]:
    template = json.loads(TEMPLATE.read_text())
    notes = []
    frame = mapping["frame"]
    roles = {i["link"]: i for i in mapping["items"]}
    body = mapping["body"]
    frames = {name: joint_frame(model, name) if roles.get(name, {}).get("role") not in ("mechanism", "ignore")
              else model.links[name].pose for name in model.links}
    frames[body] = model.links[body].pose

    # ---- links (parents first) -----------------------------------------------------------------------
    order = [body]
    parent_of = {j.child: j for j in model.joints.values()}
    while len(order) < len(model.links):
        added = False
        for name in model.links:
            if name in order:
                continue
            joint = parent_of.get(name)
            if joint is not None and joint.parent in order:
                order.append(name)
                added = True
        if not added:
            missing = [n for n in model.links if n not in order]
            notes.append(f"links without a joint chain to the body are left out: {missing}")
            break
    links = []
    for name in order:
        src = model.links[name]
        t = frames[name]
        rel = invert(t) @ src.pose
        com = rel[:3, :3] @ src.inertial.com + rel[:3, 3]
        inertia = rel[:3, :3] @ src.inertial.inertia @ rel[:3, :3].T
        mass = src.inertial.mass
        if not src.inertial.present or mass <= 0.0:
            notes.append(f"link {name} has no inertial: 1 g assumed (give it a real mass!)")
            mass, com, inertia = 0.001, np.zeros(3), np.eye(3) * 1e-8
        entry = {"name": name, "mass": round(float(mass), 7), "com": [round(float(v), 7) for v in com],
                 "inertia": _inertia_dict(inertia)}
        if name != body:
            joint = parent_of[name]
            role = roles.get(name, {}).get("role", "mechanism")
            moving = joint.type in ("revolute", "continuous") and role not in ("mechanism", "ignore")
            xyz, rpy = _rel(frames[joint.parent], t)
            j = {"name": joint.name, "type": "revolute" if moving else "fixed", "xyz": xyz, "rpy": rpy}
            if moving:
                lower, upper = joint.lower, joint.upper
                if role == "wing":
                    amp = math.radians(mapping["drive"]["stroke_amplitude_deg"] + abs(mapping["drive"]["mid_stroke_deg"]) + 12.0)
                    lower, upper = min(lower, -amp), max(upper, amp)
                j.update({"axis": [round(float(v), 7) for v in joint.axis], "lower": lower, "upper": upper,
                          "effort": joint.effort, "velocity": joint.velocity, "damping": joint.damping or 0.001})
            entry = {"name": name, "parent": joint.parent, "joint": j, **{k: v for k, v in entry.items() if k != "name"}}
        links.append(entry)

    # ---- flight frame in the body link frame -----------------------------------------------------------
    r_body = frames[body][:3, :3]
    flight_in_model = np.column_stack([frame["forward"], frame["left"], frame["up"]])
    flight_in_body = r_body.T @ flight_in_model
    flight_rpy = [round(float(v), 7) for v in matrix_rpy(flight_in_body)]

    # ---- surfaces ---------------------------------------------------------------------------------------
    up_world = np.array(frame["up"])
    fwd_world = np.array(frame["forward"])
    left_world = np.array(frame["left"])
    surfaces, wing_area, wing_span = [], 0.0, []
    sections = {s["role"]: s for s in template["surfaces"]}
    link_index = {l["name"]: l for l in links}
    for item in mapping["items"]:
        role = item["role"]
        if role not in ("wing", "tail", "fin", "canard", "control"):
            continue
        if link_index.get(item["link"], {}).get("joint", {}).get("type") != "revolute":
            notes.append(f"{item['link']} ({role}) is not on a revolute joint; it is used as a fixed surface")
        pf = planform(model, item["link"], frame, role)
        name = f"{item['side']}_{role}" if item["side"] != "center" else f"{role}_{item['link']}"
        if any(entry[1]["name"] == name for entry in surfaces):
            name = f"{name}_{item['link']}"
        template_surface = sections.get("wing" if role in ("wing", "control") else "tail", template["surfaces"][0])
        surface = {"name": name, "link": item["link"], "role": "other" if role == "control" else role,
                   "side": item["side"], "planform": {k: pf[k] for k in ("root", "span_axis", "span_length", "chord_axis",
                                                                       "normal_axis", "stations")},
                   "strips": 12 if role == "wing" else 8, "section": copy.deepcopy(template_surface["section"]),
                   "added_mass_factor": 1.0}
        if role == "wing":
            wing_area += pf["area_m2"]
            wing_span.append(pf["span_length"])
            surface["twist"] = {"joint": item["joint"], "up_sign": 1, "incidence": 0.0, "washout": 0.0, "rate_gain": 0.032,
                                "span_exponent": 1.0, "max_dynamic_twist": 0.6}
        surfaces.append((item, surface, pf))
    # partners and up signs
    names = {item["link"]: s["name"] for item, s, _ in surfaces}
    drive_joints, controls = [], []
    for item, surface, pf in surfaces:
        if item.get("partner") and item["partner"] in names:
            surface["partner"] = names[item["partner"]]
        joint = model.joints.get(item["joint"]) if item["joint"] else None
        if joint is None:
            continue
        axis_world = joint.origin[:3, :3] @ joint.axis
        centre = link_points_model(model, item["link"]).mean(axis=0) - joint.origin[:3, 3]
        if item["role"] == "wing":
            up_sign = 1 if np.dot(np.cross(axis_world, centre), up_world) > 0 else -1
            surface["twist"]["up_sign"] = up_sign
            if item.get("drive", True):
                drive_joints.append({"joint": item["joint"], "side": item["side"] if item["side"] != "center" else "left",
                                     "up_sign": up_sign})
        elif item.get("control", True):
            if item["role"] == "fin":
                up_sign = 1 if np.dot(np.cross(axis_world, -fwd_world), left_world) > 0 else -1
                mix = {"pitch": 0.0, "roll": 0.0, "yaw": 1.0}
            else:
                up_sign = 1 if np.dot(np.cross(axis_world, -fwd_world), up_world) > 0 else -1
                split = item["side"] in ("left", "right") and item["role"] in ("tail", "control")
                roll = (-1.0 if item["side"] == "left" else 1.0) if split else 0.0
                pitch = 0.0 if item["role"] == "control" else (-1.0 if item["role"] == "canard" else 1.0)
                mix = {"pitch": pitch, "roll": roll, "yaw": 0.0}
            limit = min(abs(joint.lower), abs(joint.upper), 0.6) if joint.type == "revolute" else 0.5
            inertia = _axis_inertia(link_index[item["link"]], joint.axis)
            scale = float(np.clip(inertia / 1.6e-5, 0.05, 20.0))
            controls.append({"name": surface["name"], "joint": item["joint"], "up_sign": up_sign, "mix": mix,
                             "limit": round(float(limit), 4),
                             "servo": {"stiffness": round(4.0 * scale, 4), "damping": round(0.03 * scale, 5),
                                       "slew_rate": 6.0, "torque_limit": round(0.8 * max(scale, 0.2), 4)}})
    surfaces_out = [s for _, s, _ in surfaces]
    if wing_span:
        ar = (2.0 * float(np.mean(wing_span))) ** 2 / max(wing_area, 1e-9)
        for item, surface, _ in surfaces:
            if item["role"] == "wing":
                surface["aspect_ratio"] = round(ar, 3)
    if not drive_joints:
        notes.append("no flapping wing joints were mapped: the airframe has no drive")

    # ---- body aerodynamics from the body geometry -----------------------------------------------------
    body_points = link_points_model(model, body, dense=True)
    to_flight = np.vstack([fwd_world, left_world, up_world])
    origin = frames[body][:3, 3]
    q = (body_points - origin) @ to_flight.T if len(body_points) else np.zeros((0, 3))
    body_block = copy.deepcopy(template["body"])
    if len(q):
        from .analyze import convex_hull_area
        frontal = convex_hull_area(q[:, [1, 2]])
        plan = convex_hull_area(q[:, [0, 1]])
        body_block["drag_area"] = [round(0.5 * frontal, 6), 0.0, round(1.0 * plan, 6)]
        x0, x1 = float(q[:, 0].min()), float(q[:, 0].max())
        stations = []
        for x in np.arange(x0 + 0.01, x1, 0.02):
            sel = np.abs(q[:, 0] - x) <= 0.01
            if sel.sum() >= 2:
                zs = q[sel, 2]
                stations.append([round(float(x), 4), round(float(zs.max() - zs.min()), 5), round(float(0.5 * (zs.max() + zs.min())), 5)])
        if len(stations) >= 2:
            body_block["keel"]["stations"] = stations
            body_block["keel"]["slice_length"] = 0.02
            body_block["keel"]["plane_y"] = 0.0
            body_block["keel"]["head_hinge_x"] = round(x1 - 0.2 * (x1 - x0), 4)
        body_block["drag_point"] = [0.0, 0.0, 0.0]
        notes.append("body drag area = 0.5 x frontal area of the body geometry (an unfaired body); "
                     "measure or edit body.drag_area")

    # ---- drive ---------------------------------------------------------------------------------------------
    drive_spec = mapping["drive"]
    drive = copy.deepcopy(template["drive"])
    drive["type"] = drive_spec.get("type", "prescribed")
    drive["layout"] = "dual_crank"
    # centric crank-rocker: equal down- and upstroke time (docs/mechanism_v3.md: better than v2's quick return)
    drive["four_bar"] = {"design": "target", "amplitude": round(math.radians(drive_spec["stroke_amplitude_deg"]), 6),
                         "mid_stroke": round(math.radians(drive_spec.get("mid_stroke_deg", 0.0)), 6),
                         "downstroke_ratio": 1.0, "rocker_length": 0.02, "hinge_u": 0.0, "hinge_v": 0.03365}
    drive["joints"] = drive_joints
    wing_inertia = [_axis_inertia(link_index[j_item["link"]], np.array(link_index[j_item["link"]]["joint"]["axis"]))
                    for j_item, s, _ in surfaces if j_item["role"] == "wing" and "joint" in link_index[j_item["link"]]]
    i_w = float(np.mean(wing_inertia)) if wing_inertia else 5e-4
    dt = 0.001       # the simulators' step; the core's own check: k < I / (2 dt^2), c < I / (2 dt)
    k = float(np.clip(i_w * (2.0 * math.pi * 60.0) ** 2, 20.0, 0.5 * i_w / (2.0 * dt * dt)))
    c = min(1.4 * math.sqrt(k * i_w), 0.5 * i_w / (2.0 * dt))
    drive["linkage"].update({"coupling_stiffness": round(k, 3), "coupling_damping": round(c, 5),
                             "spring_stiffness": 0.0, "spring_rest_angle": 0.0})
    f_max = float(drive_spec.get("max_frequency_hz", 10.0))
    no_load = drive["motor"]["supply_voltage"] / drive["motor"]["torque_constant"]
    drive["motor"]["gear_ratio"] = round(drive_spec.get("gear_ratio") or 0.8 * no_load / (2.0 * math.pi * f_max), 3)
    drive["speed_control"]["max_frequency"] = f_max
    drive.pop("battery", None)

    # ---- controller, launch, aero ------------------------------------------------------------------------
    mass = sum(l["mass"] for l in links)
    s_ref = max(wing_area, 1e-4)
    launch_speed = float(np.clip(math.sqrt(2.0 * mass * G / (1.23 * s_ref * 0.45)), 3.0, 20.0))
    controller = copy.deepcopy(template["controller"])
    controller["pitch"]["speed_reference"] = round(launch_speed, 3)
    controller["height"]["trim_frequency"] = round(0.7 * f_max, 3)
    launch = copy.deepcopy(template["launch"])
    launch["launch_speed"] = round(launch_speed, 3)
    aero = copy.deepcopy(template["aero"])
    aero["wake"] = {"enabled": True}
    aero["dynamic_stall"] = True
    aero["pitch_rate_effects"] = True

    airframe = {
        "format": "ornithopter-airframe/1",
        "name": mapping.get("name") or model.name,
        "description": f"Imported from {Path(model.source).name} by tools/ornithopter_import (mapping reviewed: "
                       f"{mapping.get('reviewed', False)}).  Controller gains are bird2's: tune with tools/tune_airframe.py.",
        "flight_frame": {"rpy": flight_rpy},
        "links": links,
        "surfaces": surfaces_out,
        "body": body_block,
        "drive": drive,
        "controls": controls,
        "controller": controller,
        "launch": launch,
        "aero": aero,
    }
    if not drive_joints:
        airframe.pop("drive")
    notes.append(f"mass {mass * 1000:.0f} g, wing area {wing_area * 1e4:.0f} cm^2, launch speed {launch_speed:.1f} m/s (CL 0.45)")
    return airframe, notes
