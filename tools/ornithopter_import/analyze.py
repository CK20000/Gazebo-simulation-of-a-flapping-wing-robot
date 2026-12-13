"""Finds the wings, tail, fin/rudder, canards and other control surfaces of a model and measures them.

Every link moved by a revolute (or continuous) joint is described by geometric features computed from its
meshes in the model frame with all joints at zero:

    flatness      thinnest / largest principal extent (a wing or a tail is a plate)
    area          planform area (convex hull of the points in the plate plane)
    span axis     largest principal axis, normal = smallest principal axis
    position      centroid relative to the body and to the wings
    hinge axis    direction of the joint axis (roll-like: flapping wing; pitch-like: elevator/stabilator;
                  yaw-like: rudder)
    name hints    words such as wing, tail, elevator, rudder, fin, aileron, canard in the link/joint names

Each role gets a score in [0, 1] from these features; the best one is proposed together with the reasons
and a confidence, so that the review page can show the user why.  Mirror pairs (left / right) are matched
by position and size.  The flight frame (forward, left, up) is derived from the wing pair (lateral axis) and
the tail (behind the wings).
"""
from __future__ import annotations

import math
import re

import numpy as np

from .model_io import Model, invert, link_geometry, surface_samples, transform_points

ROLES = ["wing", "tail", "fin", "canard", "control", "mechanism", "ignore"]
NAME_HINTS = {
    "wing": r"wing|aile(?!ron)|fluegel|flugel",
    "tail": r"tail|elev|stab|horiz|htail|empenn",
    "fin": r"rudder|fin|vert|vtail",
    "canard": r"canard|fore",
    "control": r"aileron|flap|flaperon|spoiler|tab",
    "mechanism": r"crank|rod|gear|motor|cam|lever|link_rod|pushrod|servo|horn",
}


def convex_hull_area(points2d: np.ndarray) -> float:
    pts = np.unique(np.round(points2d, 6), axis=0)
    if len(pts) < 3:
        return 0.0
    pts = pts[np.lexsort((pts[:, 1], pts[:, 0]))]

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in pts[::-1]:
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    hull = np.array(lower[:-1] + upper[:-1])
    x, y = hull[:, 0], hull[:, 1]
    return 0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))


def hull_polygon(points2d: np.ndarray) -> list:
    pts = np.unique(np.round(points2d, 5), axis=0)
    if len(pts) < 3:
        return pts.tolist()
    pts = pts[np.lexsort((pts[:, 1], pts[:, 0]))]

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in pts[::-1]:
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return [list(map(float, p)) for p in lower[:-1] + upper[:-1]]


def joint_frame(model: Model, link_name: str) -> np.ndarray:
    """Frame of the airframe link: the joint frame for moving links (hinge through its origin), the link frame
    otherwise."""
    joint = model.child_joint(link_name)
    if joint is not None and joint.type in ("revolute", "continuous"):
        return joint.origin
    return model.links[link_name].pose


def link_points_model(model: Model, link_name: str, dense: bool = False) -> np.ndarray:
    link = model.links[link_name]
    vertices, faces = link_geometry(link)
    if len(vertices) == 0:
        return vertices
    if dense:
        extent = np.ptp(vertices, axis=0).max() if len(vertices) else 0.1
        vertices = surface_samples(vertices, faces, max(extent / 120.0, 0.0015))
    return transform_points(link.pose, vertices)


def principal_axes(points: np.ndarray):
    centre = points.mean(axis=0)
    cov = np.cov((points - centre).T) if len(points) > 3 else np.eye(3)
    values, vectors = np.linalg.eigh(cov)
    order = np.argsort(values)[::-1]
    vectors = vectors[:, order]
    projections = (points - centre) @ vectors
    extents = projections.max(axis=0) - projections.min(axis=0) if len(points) else np.zeros(3)
    return centre, vectors, extents


def link_features(model: Model, name: str) -> dict | None:
    points = link_points_model(model, name)
    if len(points) < 4:
        return None
    centre, axes, extents = principal_axes(points)
    span_axis, chord_axis, normal = axes[:, 0], axes[:, 1], axes[:, 2]
    area = convex_hull_area(np.column_stack([(points - centre) @ span_axis, (points - centre) @ chord_axis]))
    joint = model.child_joint(name)
    axis_model = joint.origin[:3, :3] @ joint.axis if joint is not None else np.zeros(3)
    return {
        "centroid": centre, "span_axis": span_axis, "chord_axis": chord_axis, "normal": normal,
        "extents": extents, "flatness": float(extents[2] / max(extents[0], 1e-9)), "area": float(area),
        "joint": joint.name if joint is not None else "", "joint_type": joint.type if joint is not None else "",
        "axis": axis_model, "joint_origin": joint.origin[:3, 3] if joint is not None else centre,
        "parent": joint.parent if joint is not None else "",
        "limits": (joint.lower, joint.upper) if joint is not None else (0.0, 0.0),
    }


def _hint(name: str, role: str) -> float:
    return 1.0 if re.search(NAME_HINTS[role], name.lower()) else 0.0


def detect_frame(model: Model, feats: dict, body: str) -> dict:
    """Forward / left / up of the flight frame in model axes, from the wing pair and the tail."""
    reasons = []
    flat = {k: f for k, f in feats.items() if f["flatness"] < 0.25 and f["joint_type"] in ("revolute", "continuous")}
    ranked = sorted(flat.items(), key=lambda kv: kv[1]["area"], reverse=True)
    up = np.array([0.0, 0.0, 1.0])
    confidence = 0.4
    if len(ranked) >= 2:
        a, b = ranked[0][1], ranked[1][1]
        normal_mean = np.abs(a["normal"]) + np.abs(b["normal"])
        axis = int(np.argmax(normal_mean))
        up = np.zeros(3)
        up[axis] = 1.0
        if axis != 2:
            reasons.append(f"the two largest plates face model axis {'xyz'[axis]}: that axis is taken as up")
        lateral = b["centroid"] - a["centroid"]
        lateral -= up * np.dot(lateral, up)
        if np.linalg.norm(lateral) > 1e-6:
            lateral /= np.linalg.norm(lateral)
            longitudinal = np.cross(up, lateral)
            wings_x = 0.5 * (a["centroid"] + b["centroid"]) @ longitudinal
            others = [f for k, f in flat.items() if k not in (ranked[0][0], ranked[1][0])]
            if others:
                tail = max(others, key=lambda f: abs(f["centroid"] @ longitudinal - wings_x))
                sign = 1.0 if wings_x - tail["centroid"] @ longitudinal > 0 else -1.0
                forward = sign * longitudinal
                reasons.append(f"lateral axis from the two largest plates ({ranked[0][0]}, {ranked[1][0]}); "
                               f"forward points away from the plate behind them")
                confidence = 0.85
            else:
                model_x = np.array([1.0, 0.0, 0.0])
                forward = longitudinal if np.dot(longitudinal, model_x) >= 0 else -longitudinal
                reasons.append("no tail found: forward is the longitudinal direction closest to model +x (check!)")
                confidence = 0.5
        else:
            forward = np.array([1.0, 0.0, 0.0])
    else:
        forward = np.array([1.0, 0.0, 0.0])
        reasons.append("fewer than two plates on revolute joints: model +x forward, +z up assumed (check!)")
    left = np.cross(up, forward)
    return {"forward": forward.tolist(), "left": left.tolist(), "up": up.tolist(), "confidence": confidence,
            "reasons": reasons}


def classify(model: Model) -> dict:
    """Proposed mapping (see mapping.py for the schema)."""
    body = model.root
    feats = {}
    for name in model.links:
        if name == body:
            continue
        f = link_features(model, name)
        if f is not None:
            feats[name] = f
    frame = detect_frame(model, feats, body)
    fwd, left, up = (np.array(frame[k]) for k in ("forward", "left", "up"))
    to_flight = np.vstack([fwd, left, up])      # model -> flight axes
    body_points = link_points_model(model, body)
    body_centre = model.links[body].pose[:3, 3] if len(body_points) == 0 else body_points.mean(axis=0)
    moving = {k: f for k, f in feats.items() if f["joint_type"] in ("revolute", "continuous")}
    max_area = max([f["area"] for f in moving.values()] or [1e-9])
    wing_like = sorted(moving.items(), key=lambda kv: kv[1]["area"], reverse=True)[:2]
    wings_x = np.mean([to_flight @ (f["centroid"] - body_centre) for _, f in wing_like], axis=0)[0] if wing_like else 0.0
    span_ref = max([f["extents"][0] for _, f in wing_like] or [0.3])

    items = []
    for name, f in feats.items():
        c = to_flight @ (f["centroid"] - body_centre)
        n = np.abs(to_flight @ f["normal"])
        s = np.abs(to_flight @ f["span_axis"])
        a = np.abs(to_flight @ f["axis"]) if np.linalg.norm(f["axis"]) > 0 else np.zeros(3)
        flat = float(np.clip((0.3 - f["flatness"]) / 0.22, 0.0, 1.0))
        size = f["area"] / max_area
        behind = float(np.clip((wings_x - c[0]) / (0.35 * span_ref), 0.0, 1.0))
        ahead = float(np.clip((c[0] - wings_x) / (0.25 * span_ref), 0.0, 1.0))
        lateral = float(np.clip(abs(c[1]) / (0.25 * span_ref), 0.0, 1.0))
        is_moving = f["joint_type"] in ("revolute", "continuous")
        parent_role_wing = any(i["link"] == f["parent"] and i["role"] == "wing" for i in items)
        scores = {
            "wing": flat * min(1.0, size / 0.5) * s[1] ** 2 * a[0] ** 2 * (0.4 + 0.6 * lateral) + 0.3 * _hint(name + f["joint"], "wing"),
            "tail": flat * behind * n[2] ** 2 * (0.3 + 0.7 * a[1] ** 2) * (1.0 if size < 0.9 else 0.5) + 0.3 * _hint(name + f["joint"], "tail"),
            "fin": flat * behind * n[1] ** 2 * (0.3 + 0.7 * a[2] ** 2) + 0.3 * _hint(name + f["joint"], "fin"),
            "canard": flat * ahead * n[2] ** 2 * a[1] ** 2 * (1.0 if size < 0.6 else 0.3) + 0.3 * _hint(name + f["joint"], "canard"),
            "control": flat * (0.8 if parent_role_wing else 0.15) * (1.0 if size < 0.3 else 0.2) + 0.3 * _hint(name + f["joint"], "control"),
            "mechanism": (1.0 - flat) * 0.6 + 0.4 * _hint(name + f["joint"], "mechanism") + (0.3 if size < 0.02 else 0.0),
        }
        if not is_moving:
            scores = {k: (v * 0.2 if k != "mechanism" else v) for k, v in scores.items()}
        role = max(scores, key=scores.get)
        total = sum(scores.values()) + 1e-9
        confidence = scores[role] / total
        side = "left" if c[1] > 0.02 * span_ref else ("right" if c[1] < -0.02 * span_ref else "center")
        reasons = [f"flatness {f['flatness']:.2f}", f"area {f['area'] * 1e4:.0f} cm^2 ({size * 100:.0f} % of the largest)",
                   f"centroid x {c[0]:+.3f} y {c[1]:+.3f} z {c[2]:+.3f} m (flight frame, from the body)",
                   f"hinge axis |x| {a[0]:.2f} |y| {a[1]:.2f} |z| {a[2]:.2f}" if is_moving else f"joint {f['joint_type'] or 'none'} (not revolute)",
                   f"plate normal |x| {n[0]:.2f} |y| {n[1]:.2f} |z| {n[2]:.2f}"]
        hints = [r for r in NAME_HINTS if _hint(name + f["joint"], r)]
        if hints:
            reasons.append("name suggests " + ", ".join(hints))
        items.append({"link": name, "joint": f["joint"], "joint_type": f["joint_type"], "role": role, "side": side,
                      "partner": "", "confidence": round(float(confidence), 2),
                      "scores": {k: round(float(v), 3) for k, v in scores.items()}, "reasons": reasons,
                      "centroid_flight": [round(float(v), 4) for v in c], "area_m2": round(f["area"], 5),
                      "drive": role == "wing", "control": role in ("tail", "fin", "canard", "control")})
    # mirror partners
    for role in ("wing", "tail", "canard", "control"):
        group = [i for i in items if i["role"] == role]
        used = set()
        for i in group:
            if i["link"] in used or i["side"] == "center":
                continue
            best, best_err = None, 1e9
            for j in group:
                if j is i or j["link"] in used or j["side"] == i["side"] or j["side"] == "center":
                    continue
                ci, cj = np.array(i["centroid_flight"]), np.array(j["centroid_flight"])
                err = np.linalg.norm(ci - cj * np.array([1, -1, 1])) / max(span_ref, 1e-6) + \
                    abs(i["area_m2"] - j["area_m2"]) / max(i["area_m2"], j["area_m2"], 1e-9)
                if err < best_err:
                    best, best_err = j, err
            if best is not None and best_err < 0.5:
                i["partner"], best["partner"] = best["link"], i["link"]
                used.update({i["link"], best["link"]})
    lower_amp = []
    for i in items:
        if i["role"] == "wing" and i["joint"]:
            lo, hi = feats[i["link"]]["limits"]
            lower_amp.append(min(abs(lo), abs(hi)))
    amplitude = math.degrees(min(lower_amp)) * 0.8 if lower_amp else 25.0
    amplitude = float(np.clip(amplitude, 10.0, 35.0))
    return {"body": body, "frame": frame, "items": items, "span_reference_m": float(span_ref),
            "drive": {"type": "prescribed", "stroke_amplitude_deg": round(amplitude, 1), "mid_stroke_deg": 0.0,
                      "max_frequency_hz": 10.0, "gear_ratio": None}}


# ----------------------------------------------------------------------------------------------- planform

def planform(model: Model, link_name: str, frame: dict, role: str, stations: int = 24) -> dict:
    """Planform of a surface in its airframe link frame (the joint frame): root, axes, span length and
    [span_fraction, chord, leading_edge] stations, measured from densely sampled mesh points."""
    t_frame = joint_frame(model, link_name)
    inv = invert(t_frame)
    points_model = link_points_model(model, link_name, dense=True)
    p = transform_points(inv, points_model)
    r = inv[:3, :3]
    fwd, left, up = (r @ np.array(frame[k]) for k in ("forward", "left", "up"))
    centre, axes, extents = principal_axes(p)
    normal = axes[:, 2]
    if role == "fin":
        normal = left - normal * 0 if abs(np.dot(axes[:, 2], left)) > 0.5 else axes[:, 2]
    if np.dot(normal, up) < 0 and role != "fin":
        normal = -normal
    if role == "fin" and np.dot(normal, left) < 0:
        normal = -normal
    chord = fwd - normal * np.dot(fwd, normal)
    chord /= np.linalg.norm(chord) or 1.0
    span = np.cross(normal, chord)
    if np.dot(centre, span) < 0:          # outboard: from the hinge towards the surface
        span = -span
    normal = np.cross(chord, span)        # right-handed, perpendicular to the chord
    if role != "fin" and np.dot(normal, up) < 0:
        normal = -normal
    s = p @ span
    s_min, s_max = float(s.min()), float(s.max())
    s_min = max(s_min, 0.0) if s_min > -0.05 * (s_max - s_min) else s_min
    length = max(s_max - s_min, 1e-4)
    root = span * s_min + normal * float(np.mean(p @ normal))
    c = (p - root) @ chord
    edges = np.linspace(s_min, s_max, stations + 1)
    rows = []
    for k in range(stations):
        sel = (s >= edges[k]) & (s <= edges[k + 1])
        if sel.sum() < 2:
            continue
        le, te = float(c[sel].max()), float(c[sel].min())
        rows.append([round((0.5 * (edges[k] + edges[k + 1]) - s_min) / length, 5), round(le - te, 5), round(le, 5)])
    if not rows:
        rows = [[0.0, 0.05, 0.0], [1.0, 0.05, 0.0]]
    rows = [[0.0, rows[0][1], rows[0][2]]] + rows + [[1.0, rows[-1][1] * 0.5, rows[-1][2]]]
    area = float(np.trapezoid([row[1] for row in rows], [row[0] for row in rows]) * length) if hasattr(np, "trapezoid") \
        else float(np.trapz([row[1] for row in rows], [row[0] for row in rows]) * length)
    return {"root": [round(float(v), 6) for v in root], "span_axis": [round(float(v), 6) for v in span],
            "span_length": round(length, 6), "chord_axis": [round(float(v), 6) for v in chord],
            "normal_axis": [round(float(v), 6) for v in normal], "stations": rows, "area_m2": round(area, 6)}


def outlines(model: Model, frame: dict, body: str) -> dict:
    """2-D outlines (convex hulls) of every link in three flight-frame views, for the review page."""
    fwd, left, up = (np.array(frame[k]) for k in ("forward", "left", "up"))
    r = np.vstack([fwd, left, up])
    out = {}
    for name in model.links:
        p = link_points_model(model, name)
        if len(p) < 3:
            continue
        q = p @ r.T
        out[name] = {"top": hull_polygon(q[:, [0, 1]]), "side": hull_polygon(q[:, [0, 2]]), "front": hull_polygon(q[:, [1, 2]])}
    return out
