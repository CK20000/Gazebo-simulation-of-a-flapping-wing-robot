"""Reading robot models: SDF (1.6 - 1.11) and URDF, plus STL (binary / ASCII) and OBJ meshes.

Everything is converted into one small in-memory description (Model): links with their pose in the model
frame (all joints at zero), inertials, visual / collision geometry, and joints with axis and limits.
Only what an ornithopter needs is read; unsupported elements are reported in Model.warnings.
"""
from __future__ import annotations

import math
import os
import re
import struct
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np


# ----------------------------------------------------------------------------------------------- transforms

def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF / SDF convention: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def matrix_rpy(r: np.ndarray) -> tuple[float, float, float]:
    pitch = math.asin(max(-1.0, min(1.0, -r[2, 0])))
    if abs(r[2, 0]) < 0.999999:
        roll = math.atan2(r[2, 1], r[2, 2])
        yaw = math.atan2(r[1, 0], r[0, 0])
    else:
        roll = math.atan2(-r[1, 2], r[1, 1])
        yaw = 0.0
    return roll, pitch, yaw


def make_pose(xyz=(0, 0, 0), rpy=(0, 0, 0)) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = rpy_matrix(*rpy)
    t[:3, 3] = xyz
    return t


def invert(t: np.ndarray) -> np.ndarray:
    out = np.eye(4)
    out[:3, :3] = t[:3, :3].T
    out[:3, 3] = -t[:3, :3].T @ t[:3, 3]
    return out


def transform_points(t: np.ndarray, points: np.ndarray) -> np.ndarray:
    return points @ t[:3, :3].T + t[:3, 3]


# ----------------------------------------------------------------------------------------------- data

@dataclass
class Geometry:
    kind: str                      # mesh, box, cylinder, sphere
    pose: np.ndarray               # in the link frame
    mesh_path: str = ""
    mesh_uri: str = ""
    scale: tuple = (1.0, 1.0, 1.0)
    size: tuple = ()               # box (x, y, z); cylinder (radius, length); sphere (radius,)
    source: str = "visual"


@dataclass
class Inertial:
    mass: float = 0.0
    com: np.ndarray = field(default_factory=lambda: np.zeros(3))       # link frame
    inertia: np.ndarray = field(default_factory=lambda: np.zeros((3, 3)))  # about the com, link-frame axes
    present: bool = False


@dataclass
class Link:
    name: str
    pose: np.ndarray = field(default_factory=lambda: np.eye(4))  # in the model frame, joints at zero
    inertial: Inertial = field(default_factory=Inertial)
    geometry: list = field(default_factory=list)


@dataclass
class Joint:
    name: str
    type: str
    parent: str
    child: str
    origin: np.ndarray = field(default_factory=lambda: np.eye(4))  # joint frame in the model frame
    axis: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0, 0.0]))  # unit, joint frame
    lower: float = -math.pi
    upper: float = math.pi
    effort: float = 10.0
    velocity: float = 50.0
    damping: float = 0.0
    spring_stiffness: float = 0.0


@dataclass
class Model:
    name: str
    source: str
    format: str
    links: dict = field(default_factory=dict)
    joints: dict = field(default_factory=dict)
    root: str = ""
    warnings: list = field(default_factory=list)

    def child_joint(self, link: str):
        for joint in self.joints.values():
            if joint.child == link:
                return joint
        return None


# ----------------------------------------------------------------------------------------------- meshes

def load_mesh(path: str) -> tuple[np.ndarray, np.ndarray]:
    """Vertices (n, 3) and triangles (m, 3) of an STL (binary or ASCII) or OBJ file."""
    suffix = Path(path).suffix.lower()
    if suffix == ".stl":
        return _load_stl(path)
    if suffix == ".obj":
        return _load_obj(path)
    raise ValueError(f"mesh format {suffix} is not supported (STL and OBJ are); convert {path}")


def _load_stl(path: str):
    data = Path(path).read_bytes()
    if len(data) >= 84:
        count = struct.unpack_from("<I", data, 80)[0]
        if 84 + count * 50 == len(data):
            records = np.frombuffer(data, dtype=np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")]),
                                    count=count, offset=84)
            vertices = records["v"].reshape(-1, 3).astype(float)
            return vertices, np.arange(len(vertices)).reshape(-1, 3)
    text = data.decode("latin-1")
    values = re.findall(r"vertex\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)", text)
    vertices = np.array(values, dtype=float).reshape(-1, 3)
    return vertices, np.arange(len(vertices)).reshape(-1, 3)


def _load_obj(path: str):
    vertices, faces = [], []
    for line in Path(path).read_text(errors="replace").splitlines():
        if line.startswith("v "):
            vertices.append([float(v) for v in line.split()[1:4]])
        elif line.startswith("f "):
            idx = [int(p.split("/")[0]) for p in line.split()[1:]]
            idx = [i - 1 if i > 0 else len(vertices) + i for i in idx]
            for k in range(1, len(idx) - 1):
                faces.append([idx[0], idx[k], idx[k + 1]])
    return np.array(vertices, float), np.array(faces, int).reshape(-1, 3)


def resolve_uri(uri: str, model_dir: Path, search: list) -> str:
    """model://name/path, package://name/path, file://, relative or absolute paths."""
    if uri.startswith("file://"):
        uri = uri[len("file://"):]
    for prefix in ("model://", "package://"):
        if uri.startswith(prefix):
            rest = uri[len(prefix):]
            candidates = [Path(base) / rest for base in search]
            # model://<this model>/meshes/... next to the model file
            parts = rest.split("/", 1)
            if len(parts) == 2:
                candidates.append(model_dir / parts[1])
                candidates.append(model_dir.parent / rest)
            for candidate in candidates:
                if candidate.exists():
                    return str(candidate)
            return ""
    path = Path(uri)
    if not path.is_absolute():
        path = model_dir / path
    return str(path) if path.exists() else ""


def default_search_path(model_path: Path) -> list:
    out = []
    for variable in ("GZ_SIM_RESOURCE_PATH", "IGN_GAZEBO_RESOURCE_PATH", "GAZEBO_MODEL_PATH", "ROS_PACKAGE_PATH"):
        out += [p for p in os.environ.get(variable, "").split(os.pathsep) if p]
    out += [str(model_path.parent.parent), str(model_path.parent)]
    return out


# ----------------------------------------------------------------------------------------------- parsing

def _floats(text, count=None, default=None):
    if text is None:
        return default
    values = [float(v) for v in text.split()]
    if count is not None and len(values) != count:
        return default
    return values


def _sdf_pose(element) -> np.ndarray:
    pose = element.find("pose") if element is not None else None
    if pose is None or not (pose.text or "").strip():
        return np.eye(4)
    v = _floats(pose.text)
    if len(v) == 6:
        return make_pose(v[:3], v[3:])
    if len(v) == 7:   # x y z qw qx qy qz is not SDF; x y z + quaternion (SDF 1.9 "rotation_format")
        w, x, y, z = v[3], v[4], v[5], v[6]
        r = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        t = np.eye(4)
        t[:3, :3] = r
        t[:3, 3] = v[:3]
        return t
    return np.eye(4)


def _geometry(element, kind_tag: str, model_dir: Path, search: list, warnings: list, pose: np.ndarray):
    geometry = element.find("geometry")
    if geometry is None:
        return None
    mesh = geometry.find("mesh")
    if mesh is not None:
        uri_el = mesh.find("uri")
        uri = (uri_el.text or "").strip() if uri_el is not None else mesh.get("filename", "")
        scale = _floats((mesh.find("scale").text if mesh.find("scale") is not None else mesh.get("scale")), 3, [1, 1, 1])
        path = resolve_uri(uri, model_dir, search)
        if not path:
            warnings.append(f"mesh {uri} not found (set GZ_SIM_RESOURCE_PATH or pass --search)")
        return Geometry("mesh", pose, path, uri, tuple(scale), source=kind_tag)
    box = geometry.find("box")
    if box is not None:
        size = _floats(box.find("size").text if box.find("size") is not None else box.get("size"), 3, [0, 0, 0])
        return Geometry("box", pose, size=tuple(size), source=kind_tag)
    cylinder = geometry.find("cylinder")
    if cylinder is not None:
        if cylinder.find("radius") is not None:
            size = (float(cylinder.find("radius").text), float(cylinder.find("length").text))
        else:
            size = (float(cylinder.get("radius", 0)), float(cylinder.get("length", 0)))
        return Geometry("cylinder", pose, size=size, source=kind_tag)
    sphere = geometry.find("sphere")
    if sphere is not None:
        r = float(sphere.find("radius").text) if sphere.find("radius") is not None else float(sphere.get("radius", 0))
        return Geometry("sphere", pose, size=(r,), source=kind_tag)
    return None


def _inertia_matrix(values: dict) -> np.ndarray:
    ixx, iyy, izz = values.get("ixx", 0.0), values.get("iyy", 0.0), values.get("izz", 0.0)
    ixy, ixz, iyz = values.get("ixy", 0.0), values.get("ixz", 0.0), values.get("iyz", 0.0)
    return np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])


def load_sdf(path: Path, search: list) -> Model:
    tree = ET.parse(path)
    root = tree.getroot()
    model_el = root.find("model") if root.tag == "sdf" else (root if root.tag == "model" else None)
    if model_el is None:
        world = root.find("world")
        model_el = world.find("model") if world is not None else None
    if model_el is None:
        raise ValueError(f"{path}: no <model> found (give the model.sdf, not a world with <include>)")
    model = Model(model_el.get("name", path.stem), str(path), "sdf")
    model_dir = path.parent
    # SDF 1.7+ frame semantics: every pose may be relative to another named frame (link, joint, <frame>).
    local = {"__model__": (None, np.eye(4))}
    for link_el in model_el.findall("link"):
        pose_el = link_el.find("pose")
        local[link_el.get("name")] = ((pose_el.get("relative_to") if pose_el is not None else None) or "__model__",
                                      _sdf_pose(link_el))
    for joint_el in model_el.findall("joint"):
        pose_el = joint_el.find("pose")
        child_el = joint_el.find("child")
        default = child_el.text.strip() if child_el is not None else "__model__"
        local.setdefault(joint_el.get("name"), ((pose_el.get("relative_to") if pose_el is not None else None) or default,
                                               _sdf_pose(joint_el)))
    for frame_el in model_el.findall("frame"):
        pose_el = frame_el.find("pose")
        attached = frame_el.get("attached_to") or "__model__"
        local.setdefault(frame_el.get("name"), ((pose_el.get("relative_to") if pose_el is not None else None) or attached,
                                               _sdf_pose(frame_el)))
    resolved = {"__model__": np.eye(4)}

    def resolve(name, depth=0):
        if name in resolved:
            return resolved[name]
        if name not in local or depth > 64:
            model.warnings.append(f"frame {name} cannot be resolved; model frame used")
            return np.eye(4)
        parent, pose = local[name]
        result = resolve(parent, depth + 1) @ pose
        resolved[name] = result
        return result

    for link_el in model_el.findall("link"):
        link = Link(link_el.get("name"))
        link.pose = resolve(link.name)
        inertial = link_el.find("inertial")
        if inertial is not None:
            mass = float(inertial.find("mass").text) if inertial.find("mass") is not None else 0.0
            t = _sdf_pose(inertial)
            values = {}
            inertia = inertial.find("inertia")
            if inertia is not None:
                for key in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz"):
                    el = inertia.find(key)
                    values[key] = float(el.text) if el is not None else 0.0
            r = t[:3, :3]
            link.inertial = Inertial(mass, t[:3, 3].copy(), r @ _inertia_matrix(values) @ r.T, True)
        for tag in ("visual", "collision"):
            for g_el in link_el.findall(tag):
                g = _geometry(g_el, tag, model_dir, search, model.warnings, _sdf_pose(g_el))
                if g is not None:
                    link.geometry.append(g)
        model.links[link.name] = link
    for joint_el in model_el.findall("joint"):
        jtype = joint_el.get("type", "fixed")
        joint = Joint(joint_el.get("name"), jtype, joint_el.find("parent").text.strip(), joint_el.find("child").text.strip())
        if joint.parent == "world":
            continue
        joint.origin = resolve(joint.name)
        axis_el = joint_el.find("axis")
        if axis_el is not None:
            xyz_el = axis_el.find("xyz")
            axis = np.array(_floats(xyz_el.text, 3, [1, 0, 0]) if xyz_el is not None else [1, 0, 0], float)
            in_model = (xyz_el is not None and xyz_el.get("expressed_in") == "__model__") or \
                       ((axis_el.findtext("use_parent_model_frame") or "").strip().lower() in ("true", "1"))
            if in_model:
                axis = joint.origin[:3, :3].T @ axis
            joint.axis = axis / (np.linalg.norm(axis) or 1.0)
            limit = axis_el.find("limit")
            if limit is not None:
                joint.lower = float(limit.findtext("lower", default=str(joint.lower)))
                joint.upper = float(limit.findtext("upper", default=str(joint.upper)))
                joint.effort = float(limit.findtext("effort", default=str(joint.effort)))
                joint.velocity = float(limit.findtext("velocity", default=str(joint.velocity)))
            dynamics = axis_el.find("dynamics")
            if dynamics is not None:
                joint.damping = float(dynamics.findtext("damping", default="0") or 0)
                joint.spring_stiffness = float(dynamics.findtext("spring_stiffness", default="0") or 0)
        model.joints[joint.name] = joint
    children = {j.child for j in model.joints.values()}
    roots = [name for name in model.links if name not in children]
    model.root = roots[0] if roots else next(iter(model.links))
    if len(roots) > 1:
        model.warnings.append(f"several links without a parent joint: {roots}; {model.root} is taken as the body")
    return model


def load_urdf(path: Path, search: list) -> Model:
    root = ET.parse(path).getroot()
    model = Model(root.get("name", path.stem), str(path), "urdf")
    model_dir = path.parent

    def origin(element):
        o = element.find("origin") if element is not None else None
        if o is None:
            return np.eye(4)
        return make_pose(_floats(o.get("xyz"), 3, [0, 0, 0]), _floats(o.get("rpy"), 3, [0, 0, 0]))

    for link_el in root.findall("link"):
        link = Link(link_el.get("name"))
        inertial = link_el.find("inertial")
        if inertial is not None:
            t = origin(inertial)
            mass_el = inertial.find("mass")
            mass = float(mass_el.get("value", 0)) if mass_el is not None else 0.0
            values = {}
            inertia = inertial.find("inertia")
            if inertia is not None:
                values = {k: float(inertia.get(k, 0)) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")}
            r = t[:3, :3]
            link.inertial = Inertial(mass, t[:3, 3].copy(), r @ _inertia_matrix(values) @ r.T, True)
        for tag in ("visual", "collision"):
            for g_el in link_el.findall(tag):
                g = _geometry(g_el, tag, model_dir, search, model.warnings, origin(g_el))
                if g is not None:
                    link.geometry.append(g)
        model.links[link.name] = link
    joints = []
    for joint_el in root.findall("joint"):
        joint = Joint(joint_el.get("name"), joint_el.get("type", "fixed"), joint_el.find("parent").get("link"),
                      joint_el.find("child").get("link"))
        joint.origin = origin(joint_el)        # parent-relative for now
        axis_el = joint_el.find("axis")
        if axis_el is not None:
            axis = np.array(_floats(axis_el.get("xyz"), 3, [1, 0, 0]), float)
            joint.axis = axis / (np.linalg.norm(axis) or 1.0)
        limit = joint_el.find("limit")
        if limit is not None:
            joint.lower = float(limit.get("lower", joint.lower))
            joint.upper = float(limit.get("upper", joint.upper))
            joint.effort = float(limit.get("effort", joint.effort))
            joint.velocity = float(limit.get("velocity", joint.velocity))
        dynamics = joint_el.find("dynamics")
        if dynamics is not None:
            joint.damping = float(dynamics.get("damping", 0) or 0)
        if joint.type == "continuous":
            joint.lower, joint.upper = -math.pi, math.pi
        joints.append(joint)
    children = {j.child for j in joints}
    roots = [name for name in model.links if name not in children]
    model.root = roots[0] if roots else next(iter(model.links))
    # URDF link frame = joint frame: compose from the root
    placed = {model.root: np.eye(4)}
    pending = list(joints)
    while pending:
        progress = False
        for joint in list(pending):
            if joint.parent in placed:
                pose = placed[joint.parent] @ joint.origin
                placed[joint.child] = pose
                joint.origin = pose
                model.joints[joint.name] = joint
                pending.remove(joint)
                progress = True
        if not progress:
            model.warnings.append(f"joints not connected to the root: {[j.name for j in pending]}")
            break
    for name, link in model.links.items():
        link.pose = placed.get(name, np.eye(4))
    return model


def load_model(path: str, search: list | None = None) -> Model:
    p = Path(path).resolve()
    search = (search or []) + default_search_path(p)
    if p.suffix.lower() in (".urdf", ".xacro"):
        if p.suffix.lower() == ".xacro":
            raise ValueError("run xacro first: xacro robot.urdf.xacro > robot.urdf")
        return load_urdf(p, search)
    return load_sdf(p, search)


# ----------------------------------------------------------------------------------------------- geometry

def geometry_points(geometry: Geometry, samples: int = 6) -> tuple[np.ndarray, np.ndarray]:
    """Vertices and triangles of one geometry in its LINK frame (primitives tessellated coarsely)."""
    if geometry.kind == "mesh":
        if not geometry.mesh_path:
            return np.zeros((0, 3)), np.zeros((0, 3), int)
        vertices, faces = load_mesh(geometry.mesh_path)
        vertices = vertices * np.asarray(geometry.scale, float)
    elif geometry.kind == "box":
        sx, sy, sz = geometry.size
        corners = np.array([[x, y, z] for x in (-sx / 2, sx / 2) for y in (-sy / 2, sy / 2) for z in (-sz / 2, sz / 2)])
        faces = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1],
                          [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]])
        vertices = corners
    elif geometry.kind == "cylinder":
        r, length = geometry.size
        a = np.linspace(0, 2 * math.pi, 16, endpoint=False)
        ring = np.column_stack([r * np.cos(a), r * np.sin(a)])
        vertices = np.vstack([np.column_stack([ring, np.full(16, -length / 2)]), np.column_stack([ring, np.full(16, length / 2)])])
        faces = np.array([[k, (k + 1) % 16, 16 + k] for k in range(16)] + [[(k + 1) % 16, 16 + (k + 1) % 16, 16 + k] for k in range(16)])
    else:
        r = geometry.size[0]
        vertices = np.array([[r, 0, 0], [-r, 0, 0], [0, r, 0], [0, -r, 0], [0, 0, r], [0, 0, -r]])
        faces = np.array([[0, 2, 4], [2, 1, 4], [1, 3, 4], [3, 0, 4], [2, 0, 5], [1, 2, 5], [3, 1, 5], [0, 3, 5]])
    return transform_points(geometry.pose, vertices), faces


def link_geometry(link: Link, prefer: str = "visual") -> tuple[np.ndarray, np.ndarray]:
    """All vertices / triangles of a link in its link frame (visuals, else collisions)."""
    chosen = [g for g in link.geometry if g.source == prefer] or list(link.geometry)
    vertices, faces, offset = [], [], 0
    for g in chosen:
        v, f = geometry_points(g)
        if len(v) == 0:
            continue
        vertices.append(v)
        faces.append(f + offset)
        offset += len(v)
    if not vertices:
        return np.zeros((0, 3)), np.zeros((0, 3), int)
    return np.vstack(vertices), np.vstack(faces)


def surface_samples(vertices: np.ndarray, faces: np.ndarray, spacing: float) -> np.ndarray:
    """Points on the triangles (area-proportional) plus the vertices."""
    if len(faces) == 0:
        return vertices
    a, b, c = vertices[faces[:, 0]], vertices[faces[:, 1]], vertices[faces[:, 2]]
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    counts = np.minimum(np.ceil(area / (spacing * spacing)).astype(int), 400)
    rng = np.random.default_rng(1)
    rows = np.repeat(np.arange(len(faces)), counts)
    u = rng.random(len(rows))
    v = rng.random(len(rows))
    flip = u + v > 1
    u[flip], v[flip] = 1 - u[flip], 1 - v[flip]
    points = a[rows] + u[:, None] * (b - a)[rows] + v[:, None] * (c - a)[rows]
    return np.vstack([vertices, points])
