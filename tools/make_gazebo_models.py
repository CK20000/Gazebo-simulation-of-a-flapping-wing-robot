#!/usr/bin/env python3
"""Write the Gazebo Harmonic model folders of the bundled airframes into ros2/models/.

    python tools/make_gazebo_models.py            # bird2, bird3, bird3b + previews in results/gazebo_models/

Every folder holds model.sdf (links, inertials, joints, visuals, collisions and the generic ornithopter
system), model.config, airframe.json (what the system simulates) and meshes/:

  bird2   v2's bird: the original meshes (models/bird2/meshes) on the links of airframes/bird2/airframe.json,
          placed through the importer (tools/ornithopter_import) from legacy_v2/models/bird2/model.sdf
  bird3   A3 frame kit: fixed kit and bought-part exports in build/clearance; gearbox and wing/elevon
          meshes in build/mates. Each wing and elevon moves on the joint of its own simulated link. The
          gearbox internals are a visual snapshot, not additional dynamical bodies. The inexpensive plate
          collisions still use the simulated planforms.
  bird3b  B2 shares the kit CAD visuals at its own shoulder spacing. There is no detailed B2 gearbox
          mesh; its mass, inertia and drive are in the airframe, not an A3 gearbox visual.

The layout frame of the CAD (x forward, y left, z up, mm, y = 0 the plane of symmetry) is the body link
frame shifted by BODY_Y in y (tools/make_bird3_airframes.py).  Each model is checked after writing: the SDF
parses, every mesh URI exists, joints name existing links, and the airframe loads in ornithopter_cli.
A three-view preview of every model (all visuals at their rest poses) goes to results/gazebo_models/.
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import struct
import tempfile
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tools.ornithopter_import.analyze import joint_frame  # noqa: E402
from tools.ornithopter_import.model_io import load_model, make_pose  # noqa: E402
from tools.ornithopter_import.sdf_writer import rest_poses, write_model  # noqa: E402

BODY_Y = 0.023                       # body-frame y of the plane of symmetry [m]
CLEARANCE = ROOT / "build/clearance"
KIT = ROOT / "results/generative/frame_kit"
MATES = ROOT / "build/mates"
# The FC is KitFlightControllerBoard in the kit, not a separate static_FlightController file.
AVIONICS_PARTS = ["ESC", "BEC", "GPS", "Receiver", "ServoL", "ServoR"]
MOVING = {"wing_L": "link_4", "wing_R": "link_6", "elevon_L": "link_8", "elevon_R": "link_10"}
SLATE = (0.13, 0.21, 0.28, 1)
AMBER = (0.94, 0.43, 0.08, 1)
METAL = (0.52, 0.60, 0.68, 1)
SAIL = (0.85, 0.91, 0.94, 1)


# ------------------------------------------------------------------------------------------------ meshes


def read_stl(path: Path) -> np.ndarray:
    """Triangles (n, 3, 3) of a binary or ASCII STL."""
    data = path.read_bytes()
    if len(data) >= 84:
        count = struct.unpack("<I", data[80:84])[0]
        if 84 + 50 * count == len(data):
            records = np.frombuffer(data[84:], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
            return records["v"].astype(float)
    vertices = [list(map(float, line.split()[1:4])) for line in data.decode(errors="ignore").splitlines()
                if line.strip().startswith("vertex")]
    return np.array(vertices, float).reshape(-1, 3, 3)


def write_stl(path: Path, triangles: np.ndarray, header: str) -> None:
    triangles = np.asarray(triangles, np.float32)
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    lengths = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.where(lengths > 0, normals / np.maximum(lengths, 1e-30), 0.0).astype(np.float32)
    records = np.zeros(len(triangles), dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    records["n"] = normals
    records["v"] = triangles
    with path.open("wb") as handle:
        handle.write(header.encode()[:80].ljust(80, b" "))
        handle.write(struct.pack("<I", len(triangles)))
        handle.write(records.tobytes())


def layout_parts_to_body(names: list[str], paths: list[Path] | None = None) -> np.ndarray:
    """Static CAD parts (layout frame, mm) -> triangles in the body link frame [m]."""
    out = []
    for path in [CLEARANCE / f"static_{name}.npz" for name in names] + list(paths or []):
        with np.load(path) as data:
            points, facets = cluster_vertices(data["points"].astype(float), data["facets"].astype(int), VISUAL_CELL_MM)
        if not len(facets) or not np.isfinite(points).all():
            raise ValueError(f"Empty or invalid CAD mesh: {path}")
        triangles = points[facets] / 1000.0
        triangles[..., 1] += BODY_Y
        out.append(triangles)
    return np.concatenate(out) if out else np.zeros((0, 3, 3))


VISUAL_CELL_MM = 0.4      # vertex clustering of the visual meshes (the clearance meshes are tessellated at 0.05 mm)


def cluster_vertices(points: np.ndarray, facets: np.ndarray, cell: float) -> tuple[np.ndarray, np.ndarray]:
    """Decimate a triangle mesh by merging the vertices that fall into the same cell of a grid (cell [mm]):
    triangles that lose a corner disappear.  Keeps the shape to about one cell; plenty for a Gazebo visual."""
    keys = np.floor(points / cell).astype(np.int64)
    _, first, inverse = np.unique(keys, axis=0, return_index=True, return_inverse=True)
    inverse = inverse.reshape(-1)
    merged = points[first]
    tri = inverse[facets]
    keep = (tri[:, 0] != tri[:, 1]) & (tri[:, 1] != tri[:, 2]) & (tri[:, 0] != tri[:, 2])
    return merged, tri[keep]


# ------------------------------------------------------------------------------------------------ models


def make_bird2(out: Path) -> Path:
    airframe = json.loads((ROOT / "airframes/bird2/airframe.json").read_text())
    model = load_model(str(ROOT / "legacy_v2/models/bird2/model.sdf"), [str(ROOT / "models")])
    frames = {link: (joint_frame(model, link) if link != model.root else model.links[link].pose) for link in model.links}
    return write_model(airframe, out, model=model, frames=frames)


def load_kit_meshes() -> tuple[dict, dict]:
    """Use the export manifests. Never publish a half-exported kit or weld moving parts to the fuselage."""
    parts = json.loads((KIT / "kit_parts.json").read_text(encoding="utf-8"))
    files = list(CLEARANCE.glob("kit_*.npz"))
    mate_list = json.loads((MATES / "parts.json").read_text(encoding="utf-8"))
    mate = {part["key"]: part for part in mate_list}
    fixed = {"frame": [], "head": []}
    moving = {name: {"structure": [], "sail": []} for name in MOVING}
    for part in parts:
        name = part["name"]
        group = part["moving"]
        if group:
            record = mate[name]
            if record["moving"] != group or abs(record["volume_mm3"] - part["volume_mm3"]) > 0.11:
                raise ValueError(f"Stale moving-part mesh: {name}")
            category = "sail" if name.endswith("_Membrane") else "structure"
            moving[group][category].append(MATES / record["file"])
        else:
            matches = [p for p in files if p.stem.endswith("_" + name)]
            if len(matches) != 1:
                raise ValueError(f"Need one current fixed mesh for {name}, found {len(matches)}")
            fixed["head" if name == "KitHead" else "frame"].append(matches[0])
    gearbox = [MATES / p["file"] for p in mate_list if p["kind"] == "mechanism"]
    if not gearbox or not all(fixed.values()):
        raise ValueError("Incomplete mechanism or kit export")
    body = {k: layout_parts_to_body([], paths) for k, paths in fixed.items()}
    body["gearbox"] = layout_parts_to_body([], gearbox)
    body["avionics"] = layout_parts_to_body(AVIONICS_PARTS)
    body["battery"] = layout_parts_to_body(["Battery"])

    # A3 is the source layout. B2 reuses *local* wing meshes, so its joint origins
    # move the hinge lines by the required 3 mm without changing the dihedral.
    source = json.loads((ROOT / "airframes/bird3/airframe.json").read_text())
    poses = rest_poses(source)
    planforms = {s["link"]: s["planform"] for s in source["surfaces"]}
    with np.load(CLEARANCE / "wing_angles.npz") as angles:
        exported_angle = np.deg2rad(angles["wing"][angles["crank"] == 0].item())
    links = {}
    for group, link in MOVING.items():
        pose = poses[link]
        transform = pose[:3, :3]
        if group.startswith("wing"):
            # CAD is at crank zero. Joint zero instead has the planform's built-in dihedral.
            span = transform @ planforms[link]["span_axis"]
            delta = (1 if group.endswith("L") else -1) * (np.arcsin(span[2]) - exported_angle)
            c, s = np.cos(delta), np.sin(delta)
            undo_crank = np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
            transform = undo_crank.T @ transform
        # Cross-check the rest-frame transformation against the independent moving mass export.
        members = [p for p in parts if p["moving"] == group]
        centre = np.average([p["centroid"] for p in members], axis=0, weights=[p["mass_g"] for p in members])
        centre = centre / 1000 + [0, BODY_Y, 0]
        local_centre = (centre - pose[:3, 3]) @ transform
        expected = next(item["com"] for item in source["links"] if item["name"] == link)
        if np.linalg.norm(local_centre - expected) > 0.00015:
            raise ValueError(f"CAD to link transformation inconsistent: {link} at {local_centre} vs {expected}")
        links[link] = {}
        for category, paths in moving[group].items():
            if not paths:
                raise ValueError(f"Missing {group} {category}")
            vertices = layout_parts_to_body([], paths)
            links[link][category] = (vertices - pose[:3, 3]) @ transform
    print(f"{len(parts)} kit parts: {sum(len(v) for v in fixed.values())} fixed, "
          f"{sum(bool(p['moving']) for p in parts)} moving; {len(gearbox)} gearbox solids.")
    return body, links


def make_bird3(out: Path, key: str, geometry: tuple[dict, dict]) -> Path:
    airframe = json.loads((ROOT / f"airframes/{key}/airframe.json").read_text())
    fixed, links = geometry
    # Only the pack slides in the mass model. The harness follows the exported A3 routing.
    battery = fixed["battery"].copy()
    cad_x = json.loads((KIT / "ports.json").read_text())["battery_x"]
    battery[..., 0] += (airframe["_layout"]["battery_x_mm"] - cad_x) / 1000
    parts = [fixed["avionics"], battery]
    if key == "bird3":
        parts.append(fixed["gearbox"])
    with tempfile.TemporaryDirectory(dir=out) as work:
        def visual(name, triangles, colour):
            path = Path(work) / f"{name}.stl"
            write_stl(path, triangles, f"{key} {name}, link frame [m]")
            return {"path": str(path), "rgba": colour}

        body = [visual(f"{key}_frame_kit", fixed["frame"], SLATE),
                visual(f"{key}_parts", np.concatenate(parts), METAL),
                visual(f"{key}_head", fixed["head"], AMBER)]
        fixed_points = [v.reshape(-1, 3) for v in [fixed["frame"], fixed["head"], *parts]]
        lo = np.min([v.min(axis=0) for v in fixed_points], axis=0)
        hi = np.max([v.max(axis=0) for v in fixed_points], axis=0)
        body[0].update(collision_box=" ".join(f"{v:.6f}" for v in hi - lo),
                       collision_pose=[*((lo + hi) / 2).tolist(), 0, 0, 0])
        meshes = {}
        for surface in airframe["surfaces"]:
            local = links[surface["link"]]
            meshes[surface["link"]] = [visual(surface["name"] + "_structure", local["structure"], SLATE),
                                       visual(surface["name"] + "_sail", local["sail"], SAIL)]
        return write_model(airframe, out, body_mesh=body, link_meshes=meshes)


# ------------------------------------------------------------------------------------------------ checks


def check_model(folder: Path, cli: Path) -> list[str]:
    problems = []
    sdf = folder / "model.sdf"
    try:
        tree = ET.parse(sdf)
    except ET.ParseError as error:
        return [f"{sdf}: XML error {error}"]
    model = tree.getroot().find("model")
    links = {link.get("name") for link in model.findall("link")}
    for joint in model.findall("joint"):
        for tag in ("parent", "child"):
            if joint.findtext(tag) not in links:
                problems.append(f"joint {joint.get('name')}: {tag} {joint.findtext(tag)} is not a link")
    for uri in tree.getroot().iter("uri"):
        text = uri.text.strip()
        if text.startswith("model://"):
            target = folder.parent / text[len("model://"):]
            if not target.exists():
                problems.append(f"missing mesh {text}")
    plugin = model.find("plugin")
    if plugin is None or plugin.get("filename") != "ornithopter_system":
        problems.append("no ornithopter_system plugin")
    else:
        airframe_file = folder.parent / plugin.findtext("airframe")
        if not airframe_file.exists():
            problems.append(f"plugin airframe {airframe_file} missing")
    airframe = json.loads((folder / "airframe.json").read_text())
    names = {link["name"] for link in airframe["links"]}
    if names != links:
        problems.append(f"links differ: sdf {sorted(links)} airframe {sorted(names)}")
    source = json.loads((ROOT / "airframes" / folder.name / "airframe.json").read_text())
    if source != airframe:
        problems.append("installed airframe differs from the trimmed input")
    for item in airframe["links"]:
        node = model.find(f"link[@name='{item['name']}']/inertial")
        if node is None:
            problems.append(f"missing inertial for {item['name']}")
            continue
        values = [float(node.findtext("mass")), *map(float, node.findtext("pose").split()[:3])]
        expected = [item["mass"], *item["com"]]
        for key, value in item["inertia"].items():
            values.append(float(node.findtext("inertia/" + key)))
            expected.append(value)
        if not np.allclose(values, expected, rtol=5e-6, atol=1e-12):
            problems.append(f"mass, centroid or inertia mismatch: {item['name']}")
    env = dict(os.environ)
    if os.name == "nt":
        env["PATH"] = r"D:\MYSYS2\ucrt64\bin;" + env.get("PATH", "")
    result = subprocess.run([str(cli), "info", "--airframe", str(folder / "airframe.json")], capture_output=True,
                            text=True, env=env, cwd=str(ROOT))
    if result.returncode != 0:
        problems.append("ornithopter_cli info failed: " + (result.stdout + result.stderr).strip().splitlines()[-1])
    return problems


def pose_matrix(text: str | None) -> np.ndarray:
    values = [float(v) for v in (text or "0 0 0 0 0 0").split()]
    return make_pose(values[:3], values[3:6])


def sdf_visual_triangles(folder: Path) -> list[tuple[str, np.ndarray]]:
    """All visuals of model.sdf at the rest pose, in the model frame (for the preview)."""
    tree = ET.parse(folder / "model.sdf")
    out = []
    for link in tree.getroot().find("model").findall("link"):
        link_pose = pose_matrix(link.findtext("pose"))
        for visual in link.findall("visual"):
            pose = link_pose @ pose_matrix(visual.findtext("pose"))
            mesh = visual.find("geometry/mesh")
            if mesh is None:
                continue
            path = folder.parent / mesh.findtext("uri").strip()[len("model://"):]
            scale = np.array([float(v) for v in (mesh.findtext("scale") or "1 1 1").split()])
            triangles = read_stl(path) * scale
            points = triangles.reshape(-1, 3) @ pose[:3, :3].T + pose[:3, 3]
            out.append((link.get("name"), points.reshape(-1, 3, 3)))
    return out


def preview(folder: Path, path: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection
    parts = sdf_visual_triangles(folder)
    fig, axes = plt.subplots(1, 3, figsize=(15, 5.2))
    views = (("top (x forward, y left)", 0, 1), ("side (x forward, z up)", 0, 2), ("front (y left, z up)", 1, 2))
    colours = ["#555555", "#1f77b4", "#2ca02c", "#d62728", "#9467bd", "#8c564b", "#e377c2", "#17becf"]
    names = []
    for name, _ in parts:
        if name not in names:
            names.append(name)
    for ax, (title, i, j) in zip(axes, views):
        for name, triangles in parts:
            if len(triangles) > 60000:
                triangles = triangles[:: len(triangles) // 60000 + 1]
            polygons = triangles[:, :, [i, j]]
            colour = colours[names.index(name) % len(colours)]
            thin = len(triangles) < 5000           # plates: outline them, or they vanish when seen edge-on
            ax.add_collection(PolyCollection(polygons, facecolors=colour, edgecolors=colour if thin else "none",
                                             linewidths=0.6 if thin else 0.0, alpha=0.35))
        everything = np.concatenate([t.reshape(-1, 3) for _, t in parts])
        ax.set_xlim(everything[:, i].min() - 0.02, everything[:, i].max() + 0.02)
        ax.set_ylim(everything[:, j].min() - 0.02, everything[:, j].max() + 0.02)
        ax.set_aspect("equal")
        ax.set_title(title)
        ax.grid(alpha=0.3)
        if i == 0:
            ax.invert_xaxis()
    handles = [plt.Rectangle((0, 0), 1, 1, color=colours[k % len(colours)], alpha=0.5) for k in range(len(names))]
    fig.legend(handles, names, loc="lower center", ncol=len(names))
    fig.suptitle(f"Gazebo model {folder.name}: visuals at the rest pose (model frame, m)")
    fig.tight_layout(rect=(0, 0.06, 1, 0.95))
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", type=Path, default=ROOT / "ros2/models")
    parser.add_argument("--previews", type=Path, default=ROOT / "results/gazebo_models")
    parser.add_argument("--cli", type=Path, default=ROOT / ("build/core/ornithopter_cli.exe" if os.name == "nt" else "build/core/ornithopter_cli"))
    args = parser.parse_args()
    args.previews.mkdir(parents=True, exist_ok=True)
    args.out.mkdir(parents=True, exist_ok=True)
    geometry = load_kit_meshes()
    # Stage first: a missing or changing upstream export must not spoil the installed models.
    with tempfile.TemporaryDirectory(dir=args.out) as stage:
        staging = Path(stage)
        folders = [make_bird2(staging), make_bird3(staging, "bird3", geometry), make_bird3(staging, "bird3b", geometry)]
        for folder in folders:
            problems = check_model(folder, args.cli)
            if problems:
                raise ValueError(f"{folder.name}: {problems}")
            preview(folder, staging / f"{folder.name}.png")
        for folder in folders:
            target = args.out / folder.name
            shutil.copytree(folder, target, dirs_exist_ok=True)
            shutil.copyfile(staging / f"{folder.name}.png", args.previews / f"{folder.name}.png")
            size = sum(p.stat().st_size for p in folder.rglob("*") if p.is_file()) / 1e6
            print(f"{target}: OK ({size:.1f} MB)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
