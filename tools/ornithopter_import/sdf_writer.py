"""airframe.json (+ the source model for its meshes) -> a Gazebo Harmonic model folder:

    <out>/<name>/model.config
    <out>/<name>/model.sdf          links in the airframe frames, inertials, joints, visuals, collisions,
                                    and the generic ornithopter system (ros2/src/ornithopter_system.cpp)
    <out>/<name>/airframe.json      the physics description the system loads
    <out>/<name>/meshes/...         meshes copied from the source model, or generated plates

Put <out> on GZ_SIM_RESOURCE_PATH (the ROS 2 package does that for its own models) and include the model
with <uri>model://<name></uri>.
"""
from __future__ import annotations

import json
import math
import shutil
import struct
from pathlib import Path
from xml.sax.saxutils import escape

import numpy as np

from .model_io import Model, invert, make_pose, matrix_rpy


def _pose_text(t: np.ndarray) -> str:
    r, p, y = matrix_rpy(t[:3, :3])
    x = t[:3, 3]
    return " ".join(f"{v:.7g}" for v in (x[0], x[1], x[2], r, p, y))


def rest_poses(airframe: dict) -> dict:
    poses = {}
    for link in airframe["links"]:
        joint = link.get("joint")
        if joint is None:
            poses[link["name"]] = np.eye(4)
        else:
            poses[link["name"]] = poses[link["parent"]] @ make_pose(joint["xyz"], joint["rpy"])
    return poses


def write_plate_stl(path: Path, surface: dict, thickness: float = 0.001) -> None:
    """Thin plate mesh of a planform (link frame), binary STL in metres."""
    pf = surface["planform"]
    root = np.array(pf["root"])
    span = np.array(pf["span_axis"])
    chord = np.array(pf["chord_axis"])
    normal = np.array(pf["normal_axis"])
    rows = pf["stations"]
    le = [root + span * (r[0] * pf["span_length"]) + chord * r[2] for r in rows]
    te = [root + span * (r[0] * pf["span_length"]) + chord * (r[2] - r[1]) for r in rows]
    triangles = []
    for k in range(len(rows) - 1):
        quad = [le[k], le[k + 1], te[k + 1], te[k]]
        for offset in (thickness / 2, -thickness / 2):
            q = [p + normal * offset for p in quad]
            if offset > 0:
                triangles += [(q[0], q[1], q[2]), (q[0], q[2], q[3])]
            else:
                triangles += [(q[0], q[2], q[1]), (q[0], q[3], q[2])]
    with open(path, "wb") as handle:
        handle.write(b"ornithopter_import plate".ljust(80, b" "))
        handle.write(struct.pack("<I", len(triangles)))
        for a, b, c in triangles:
            n = np.cross(b - a, c - a)
            n = n / (np.linalg.norm(n) or 1.0)
            handle.write(struct.pack("<12fH", *n, *a, *b, *c, 0))


def write_model(airframe: dict, out_dir: Path, model: Model | None = None, body_mesh: dict | None = None,
                frames: dict | None = None, link_meshes: dict | None = None) -> Path:
    """frames: airframe link frames in the source model (from the importer); without a source model the
    surfaces are drawn as plates and the body as `body_mesh` = {"path", "scale", "pose": [x y z r p y]}
    (or a list of such dicts; the first may carry "collision_box": "lx ly lz" and "collision_pose").
    `link_meshes` optionally replaces the visual plates with meshes in their respective link frames.
    The simple, inexpensive plate collisions are retained. A custom mesh can specify `rgba`."""
    name = airframe["name"]
    folder = out_dir / name
    meshes = folder / "meshes"
    meshes.mkdir(parents=True, exist_ok=True)
    poses = rest_poses(airframe)
    body_meshes = [] if body_mesh is None else (list(body_mesh) if isinstance(body_mesh, (list, tuple)) else [body_mesh])
    lines = ['<?xml version="1.0"?>', '<sdf version="1.9">', f'  <model name="{name}">',
             f'    <!-- written by tools/ornithopter_import from airframe.json; the physics is in airframe.json -->']
    copied = {}
    surfaces_by_link = {}
    for surface in airframe.get("surfaces", []):
        surfaces_by_link.setdefault(surface["link"], []).append(surface)
    for link in airframe["links"]:
        lname = link["name"]
        i = link["inertia"]
        lines += [f'    <link name="{lname}">', f'      <pose>{_pose_text(poses[lname])}</pose>',
                  '      <inertial>', f'        <pose>{" ".join(f"{v:.7g}" for v in link["com"])} 0 0 0</pose>',
                  f'        <mass>{link["mass"]:.7g}</mass>',
                  f'        <inertia><ixx>{i["ixx"]:.6g}</ixx><ixy>{i["ixy"]:.6g}</ixy><ixz>{i["ixz"]:.6g}</ixz>'
                  f'<iyy>{i["iyy"]:.6g}</iyy><iyz>{i["iyz"]:.6g}</iyz><izz>{i["izz"]:.6g}</izz></inertia>',
                  '      </inertial>']
        visuals = []
        materials = {}
        if model is not None and lname in model.links and frames is not None:
            src = model.links[lname]
            to_frame = invert(frames[lname]) @ src.pose
            for k, g in enumerate(src.geometry):
                pose = to_frame @ g.pose
                if g.kind == "mesh":
                    if not g.mesh_path:
                        continue
                    if g.mesh_path not in copied:
                        target = meshes / f"{Path(g.mesh_path).stem}_{len(copied)}{Path(g.mesh_path).suffix}"
                        shutil.copyfile(g.mesh_path, target)
                        copied[g.mesh_path] = target.name
                    geometry = (f'<mesh><uri>model://{name}/meshes/{copied[g.mesh_path]}</uri>'
                                f'<scale>{" ".join(f"{v:.7g}" for v in g.scale)}</scale></mesh>')
                elif g.kind == "box":
                    geometry = f'<box><size>{" ".join(f"{v:.7g}" for v in g.size)}</size></box>'
                elif g.kind == "cylinder":
                    geometry = f'<cylinder><radius>{g.size[0]:.7g}</radius><length>{g.size[1]:.7g}</length></cylinder>'
                else:
                    geometry = f'<sphere><radius>{g.size[0]:.7g}</radius></sphere>'
                visuals.append((g.source, k, _pose_text(pose), geometry))
        else:
            custom = body_meshes if lname == airframe["links"][0]["name"] else (link_meshes or {}).get(lname, [])
            for k, surface in enumerate(surfaces_by_link.get(lname, [])):
                file = f"{surface['name']}_plate.stl"
                write_plate_stl(meshes / file, surface)
                geometry = f'<mesh><uri>model://{name}/meshes/{file}</uri></mesh>'
                if not custom:
                    visuals.append(("visual", k, "0 0 0 0 0 0", geometry))
                visuals.append(("collision", k, "0 0 0 0 0 0", geometry))
            if custom:
                for index, item in enumerate(custom):
                    file = Path(item["path"]).name
                    shutil.copyfile(item["path"], meshes / file)
                    scale = " ".join(f"{v:.7g}" for v in item.get("scale", [1, 1, 1]))
                    geometry = f'<mesh><uri>model://{name}/meshes/{file}</uri><scale>{scale}</scale></mesh>'
                    pose = " ".join(f"{v:.7g}" for v in item.get("pose", [0, 0, 0, 0, 0, 0]))
                    visuals.append(("visual", 90 + index, pose, geometry))
                    if "rgba" in item:
                        materials[90 + index] = " ".join(str(v) for v in item["rgba"])
            if lname == airframe["links"][0]["name"] and body_meshes:
                first = body_meshes[0]
                collision_pose = " ".join(f"{v:.7g}" for v in first.get("collision_pose", first.get("pose", [0, 0, 0, 0, 0, 0])))
                visuals.append(("collision", 99, collision_pose,
                                f'<box><size>{first.get("collision_box", "0.3 0.06 0.08")}</size></box>'))
        for kind, k, pose, geometry in visuals:
            lines += [f'      <{kind} name="{kind}_{k}">', f'        <pose>{pose}</pose>',
                      f'        <geometry>{geometry}</geometry>']
            if kind == "visual" and k in materials:
                colour = materials[k]
                lines.append(f'        <material><ambient>{colour}</ambient><diffuse>{colour}</diffuse></material>')
            lines.append(f'      </{kind}>')
        lines.append('    </link>')
    for link in airframe["links"]:
        joint = link.get("joint")
        if joint is None:
            continue
        lines += [f'    <joint name="{joint["name"]}" type="{joint["type"]}">', f'      <parent>{link["parent"]}</parent>',
                  f'      <child>{link["name"]}</child>', '      <pose>0 0 0 0 0 0</pose>']
        if joint["type"] == "revolute":
            lines += ['      <axis>', f'        <xyz>{" ".join(f"{v:.7g}" for v in joint["axis"])}</xyz>',
                      f'        <limit><lower>{joint["lower"]:.6g}</lower><upper>{joint["upper"]:.6g}</upper>'
                      f'<effort>{joint.get("effort", 10):.6g}</effort><velocity>{joint.get("velocity", 50):.6g}</velocity></limit>',
                      f'        <dynamics><damping>{joint.get("damping", 0.001):.6g}</damping></dynamics>', '      </axis>']
        lines.append('    </joint>')
    lines += [f'    <plugin filename="ornithopter_system" name="ornithopter_gz::OrnithopterSystem">',
              f'      <airframe>{name}/airframe.json</airframe>', f'      <namespace>{name}</namespace>',
              '      <publish_rate>50</publish_rate>', '    </plugin>', '  </model>', '</sdf>', '']
    (folder / "model.sdf").write_text("\n".join(lines))
    (folder / "model.config").write_text(
        f'<?xml version="1.0"?>\n<model>\n  <name>{name}</name>\n  <version>1.0</version>\n  <sdf version="1.9">model.sdf</sdf>\n'
        f'  <description>{escape(airframe.get("description", ""))}</description>\n</model>\n')
    (folder / "airframe.json").write_text(json.dumps(airframe, indent=1) + "\n")
    return folder
