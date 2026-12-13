#!/usr/bin/env python3
"""Build the bird3 / bird3b airframe descriptions from bird2's airframe, the v3 mechanism CAD and the
airframe layout (cad/bird3_airframe.FCStd).

  bird3   concept A iteration 5 (cad/bird3_flapping_mechanism.FCStd): dual crank on two meshing output
          gears, motor along the body axis, four-bar per wing, shoulders at y = +-22 mm; bought motor and
          pinion, wire-EDM gears, flanged bearings, built-up D-flat cranks, dog-bone Ti torsion bars
          (tools/freecad/build_mechanism_hardware.py).
  bird3b  concept B iteration 4 (cad/bird3b_inplane_mechanism.FCStd): central crank, gears parallel to the
          body, plane crank with RSSR pushrods, shoulders at y = +-25 mm; the same motor and pinion.

Both carry the same airframe layout (frame kit): 3S LiPo under the avionics tray, ESC, BEC, flight controller,
receiver, GPS, two tail servos behind the gearbox, the wiring harness, the head.  The bought parts carry the
catalogue masses of real products (MOTOR, KIT_BOUGHT below) at the places and with the sizes they have in the CAD
(results/generative/frame_kit/components.json); printed and cut parts, wires, plugs and ties carry their CAD
masses (kit_parts.json, written by tools/freecad/check_kit.py export_kit).  The mass budget lists every
component with its source and position; the fuselage link ("dummy") gets their summed mass, centre of mass and
inertia (boxes and rods analytically, kit parts as point masses at their CAD centroids).  The battery is placed
along x - inside the slide its straps allow - so that the whole aircraft balances at the CG target.  --camera
adds a camera on the ears of the knees (the CAD has the mount, no camera).

Wings and tail keep bird2's planforms; their links take the mass properties of the CAD wings and elevons
(results/generative/wings_tail/mass_properties.json from tools/freecad/build_wings_tail.py: carbon tube spar,
root rib and one diagonal, five printed aerofoil ribs, sewn ripstop sail, two-point wing root) and the wing
section is the 4 % cambered plate of tools/wing_study.py - the line the ribs are printed to.  The wing hinges
move to the shoulders of the new mechanism.  The body drag area and the
side-view keel stations come from the shell sections in cad/bird3_shell_sections.json (kit: build-up estimate).

    python tools/make_bird3_airframes.py             # writes both airframes and results/layout/mass_budget.md
    python tools/make_bird3_airframes.py --dry-run   # prints the budget only

The airframes are written with bird2's controller gains and trims; retune them with
tools/compare_v2_v3.py --write-trims or tools/tune_airframe.py (trim at the design speed, speed-matched level flight).
"""
from __future__ import annotations

import argparse
import copy
import json
import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
BODY_Y = 23.0          # body-frame y of the plane of symmetry [mm]
HINGE_Z = 37.5         # body z of the wing hinge axes [mm] (bird2's value, kept)
CG_TARGET_X = 54.0     # aircraft centre of gravity target, body x [mm] (bird2: 54 mm, static margin ~10 %)
# The uncovered frame kit with its dorsal fin needs a little more static margin: in the simulator the climb at the
# 11.5 Hz frequency limit departs in roll with the CG at 54-56 mm and is clean from 57 to 59 mm (level flight, climb
# and motor-off glide all pass, docs/mechanism_v3.md "flight checks").  The battery slides in its straps to set it.
CG_TARGET_X_KIT = 57.5
BODY_DRAG_COEFFICIENT = 0.20   # assumption: faired body incl. wing-root windows and seams, on its largest section
WINGS_TAIL_MASS = ROOT / "results/generative/wings_tail/mass_properties.json"
# Wing section of the CAD wing: the sail lies on five printed ribs whose flanges follow a parabolic arc with 4 %
# camber from the top of the spar to the trailing edge (tools/freecad/build_wings_tail.py, CAMBER); polar
# parameters of tools/wing_study.py "cambered plate 4 %" (flight power -8.5 % against a flat membrane)
CAMBERED_PLATE_4 = {"alpha_zero_lift": -0.08, "cd0": 0.022, "alpha_stall": math.radians(12.0), "suction_efficiency": 0.6}
# Tail servo Hitec HS-55 seen at the elevon joint, through the 7.1 mm arm and the 10 mm horn (x 1.41 in torque,
# x 0.71 in speed): 1.2 kg cm at 4.8 V = 0.118 N m -> 0.165 N m; 0.18 s / 60 deg = 5.8 rad/s -> 4.1 rad/s.
# The largest elevon hinge moment in the flight checks is about 0.03 N m (docs/mechanism_v3.md).
TAIL_SERVO = {"torque_limit": 0.165, "slew_rate": 4.1}
# Motor of both concepts: Hacker A10-9L (part 97100009): kv 1700 rpm/V, Ri 0.18 ohm, Io 0.72 A at 8.4 V, 20 g,
# 21 x 25 mm, 2 mm shaft, 75 W for 15 s, 2-3 LiPo cells (Hacker catalogue).
MOTOR = {
    "torque_constant": 0.005617,     # 60 / (2 pi kv) [N m/A]
    "winding_resistance": 0.21,      # Ri + 0.03 ohm for the ESC and the leads
    "no_load_current": 0.72,
    "rotor_inertia": 7.0e-7,         # estimate: 9 g bell of 19 mm mean diameter
    "current_limit": 7.5,            # the 75 W / 15 s rating at 10 V under load
}
MOTOR_MASS_G, MOTOR_LENGTH, MOTOR_DIAMETER = 20.0, 25.0, 21.0
MOTOR_LABEL = "motor Hacker A10-9L (kv 1700, 21 x 25 mm)"
# Gear trains (docs/mechanism_v3.md): stage 1 module 0.3, bought brass pinion z12 (Maedler 260 012 00), 7075 gear;
# stage 2 cut on the steel pinion shaft.
GEAR_RATIO = {"A3": 71.0 / 12.0 * 34.0 / 10.0, "B2": 80.0 / 12.0 * 36.0 / 10.0}       # 20.117, 24.0
# Bought parts of the legacy structures (wireframe, shell): label, group, mass [g], size [mm] (x, y, z)
COMPONENTS = {
    "battery": ("battery Gens ace 3S 1300 mAh 25C (72 x 35 x 24 mm)", "power", 108.0, (72.0, 35.0, 24.0)),
    "esc": ("ESC 20 A BLHeli_S (Racerstar RS20A class) with leads, in its clip", "power", 8.2, (27.0, 13.0, 5.0)),
    "fc": ("flight controller F405, 30.5 mm board on grommets", "avionics", 9.0, (36.0, 36.0, 6.1)),
    "rx": ("receiver RadioMaster RP1 V2 ExpressLRS with antenna, in its clip", "avionics", 2.2, (13.0, 11.0, 3.0)),
    "gps": ("GPS + compass GEPRC GEP-M10 on the arch-hub cradle", "avionics", 7.8, (22.0, 22.0, 8.2)),
    "servo": ("tail servo Hitec HS-55", "controls", 8.0, (22.8, 11.6, 22.0)),
    "wiring": ("wiring harness, connectors, XT30, heat shrink", "power", 11.0, (110.0, 20.0, 10.0)),
}
# Bought parts of the kit build: name in cad/bird3_airframe.FCStd -> (label, group, catalogue mass [g]).  Place
# and size come from the CAD (components.json).  The masses include what is supplied with the part: the leads and
# the XT60 of the pack, the leads of the ESC, the antenna of the receiver, lead and arm of a servo.
KIT_BOUGHT = {
    "Battery": ("battery Gens ace 3S 1300 mAh 25C (72 x 35 x 24 mm) with leads and XT60", "power", 108.0),
    "ESC": ("ESC Hobbywing XRotor Micro 20A (24 x 13.9 x 5.5 mm) with its leads", "power", 7.0),
    "BEC": ("BEC Matek Micro BEC 6-30 V to 5 V / 1.5 A (supply of the two servos)", "power", 1.0),
    "FlightController": ("flight controller, 30.5 mm F405-class board on grommets", "avionics", 9.0),
    "Receiver": ("receiver RadioMaster RP1 V2 ExpressLRS with its T antenna", "avionics", 2.2),
    "GPS": ("GPS + compass, M10 module 22 x 22 mm, on the cradle of the arch hub", "avionics", 7.8),
    "ServoL": ("tail servo L Hitec HS-55 with lead and arm", "controls", 8.0),
    "ServoR": ("tail servo R Hitec HS-55 with lead and arm", "controls", 8.0),
}
KIT_COMPONENTS = ROOT / "results/generative/frame_kit/components.json"
KIT_PORTS = ROOT / "results/generative/frame_kit/ports.json"
# An optional camera on the ears of the two knees (tools/freecad/build_frame_kit.py CAMERA_AXIS): the mount is in
# the CAD, a camera is not.  19 mm "micro" FPV cameras weigh 5 to 9 g.
CAMERA_CENTRE = (156.0, 0.0, 46.0)
CAMERA_SIZE = (20.0, 19.0, 19.0)


def battery_slide():
    """Centre positions between which the pack can slide with both straps over it, and where it is in the CAD
    (ports.json, written by tools/freecad/build_frame_kit.py)."""
    data = json.loads(KIT_PORTS.read_text())
    return tuple(data["battery_slide"]), data["battery_x"]


BATTERY_SLIDE = battery_slide()[0] if KIT_PORTS.exists() else (90.0, 106.0)

# ----------------------------------------------------------------------------------------- geometry helpers


def box(mass_g, centre, size):
    """Uniform box: mass [g], centre [mm], edge lengths [mm] along x, y, z."""
    sx, sy, sz = size
    m = mass_g
    inertia = np.diag([m * (sy * sy + sz * sz) / 12.0, m * (sx * sx + sz * sz) / 12.0, m * (sx * sx + sy * sy) / 12.0])
    return m, np.array(centre, float), inertia


def rod_x(mass_g, centre, length, diameter):
    """Solid round rod along x."""
    r = diameter / 2.0
    m = mass_g
    inertia = np.diag([m * r * r / 2.0, m * (3 * r * r + length * length) / 12.0, m * (3 * r * r + length * length) / 12.0])
    return m, np.array(centre, float), inertia


def cylinder_y(mass_g, centre, length, diameter):
    """Solid cylinder with its axis along y (a motor across the body)."""
    r = diameter / 2.0
    m = mass_g
    inertia = np.diag([m * (3 * r * r + length * length) / 12.0, m * r * r / 2.0, m * (3 * r * r + length * length) / 12.0])
    return m, np.array(centre, float), inertia


def points(mass_g, xyz, weights):
    """Mass spread over sample points with relative weights."""
    xyz = np.asarray(xyz, float)
    w = np.asarray(weights, float)
    w = w / w.sum() * mass_g
    centre = (xyz * w[:, None]).sum(axis=0) / mass_g
    d = xyz - centre
    inertia = np.zeros((3, 3))
    for k in range(3):
        for j in range(3):
            if k == j:
                others = [i for i in range(3) if i != k]
                inertia[k, k] = (w * (d[:, others[0]] ** 2 + d[:, others[1]] ** 2)).sum()
            else:
                inertia[k, j] = -(w * d[:, k] * d[:, j]).sum()
    return mass_g, centre, inertia


def rounded_rectangle_perimeter(w, zb, zt, r, n=48):
    """Points (y, z) and segment lengths along a rounded rectangle (half-width w, z from zb to zt)."""
    h = zt - zb
    r = min(r, w, h / 2.0)
    zc = (zt + zb) / 2.0
    pts = []
    # corner centres
    corners = [(w - r, zt - r, 0.0), (-(w - r), zt - r, 90.0), (-(w - r), zb + r, 180.0), (w - r, zb + r, 270.0)]
    for cy, cz, start in corners:
        for k in range(n // 4):
            a = math.radians(start + 90.0 * (k + 0.5) / (n // 4))
            pts.append((cy + r * math.cos(a), cz + r * math.sin(a)))
    # straight parts as extra samples
    for z in np.linspace(zb + r, zt - r, 6):
        pts.append((w, z))
        pts.append((-w, z))
    for y in np.linspace(-(w - r), w - r, 6):
        pts.append((y, zt))
        pts.append((y, zb))
    pts = np.array(pts)
    perimeter = 2 * (2 * (w - r) + (h - 2 * r)) + 2 * math.pi * r
    weights = np.full(len(pts), perimeter / len(pts))
    _ = zc
    return pts, weights, perimeter


def section_area(w, zb, zt, r):
    h = zt - zb
    r = min(r, w, h / 2.0)
    return 2.0 * w * h - (4.0 - math.pi) * r * r


def shell_sections():
    data = json.loads((ROOT / "cad/bird3_shell_sections.json").read_text())
    return np.array(data["sections"], float), data


def interpolate_section(sections, x):
    return [float(np.interp(x, sections[:, 0], sections[:, k])) for k in range(1, 5)]


def shell_component(mass_g):
    """The shell as a thin wall of uniform thickness: rings of sample points every 4 mm along x."""
    sections, _ = shell_sections()
    xs = np.arange(sections[0, 0], sections[-1, 0] + 1e-9, 4.0)
    all_pts, all_w = [], []
    for x in xs:
        w, zb, zt, r = interpolate_section(sections, x)
        pts, weights, _ = rounded_rectangle_perimeter(w, zb, zt, r)
        for (y, z), wt in zip(pts, weights):
            all_pts.append((x, y, z))
            all_w.append(wt)
    return points(mass_g, all_pts, all_w)


KEEL_OUTLINE = [(-150, 16), (-150, 30), (-100, 30), (-84, 44), (-62, 44), (-50, 36), (36, 36), (38, -12.5),
                (104, -12.5), (110, -10.5), (130, -10.5), (130, 28), (150, 28), (150, -10.5), (165, -10.5),
                (165, -17), (55, -17), (45, -19), (-40, -15)]


def keel_component(mass_g):
    """Keel plate in the plane of symmetry (outline from cad/bird3_airframe.FCStd), sampled on a 2 mm grid."""
    from matplotlib.path import Path as PolyPath
    outline = PolyPath(KEEL_OUTLINE)
    xs, zs = np.meshgrid(np.arange(-150, 166, 2.0), np.arange(-20, 46, 2.0))
    grid = np.column_stack([xs.ravel(), zs.ravel()])
    inside = grid[outline.contains_points(grid)]
    xyz = np.column_stack([inside[:, 0], np.zeros(len(inside)), inside[:, 1]])
    return points(mass_g, xyz, np.ones(len(inside)))


def frame_component(frame_path, pads_g=4.0):
    """Generative wireframe frame (tools/wireframe_frame.py): struts as mass points along their length, node
    spheres, mount pads spread over the mount nodes."""
    frame = json.loads(Path(frame_path).read_text())
    nodes = np.array(frame["nodes"], float)
    rho = frame["material_data"]["rho"] * 1000.0          # g/mm^3 -> g/cm^3 ... kept in g/mm^3 below
    rho = frame["material_data"]["rho"]
    pts, weights = [], []
    for i, j, d in frame["members"]:
        a, b = nodes[i], nodes[j]
        length = float(np.linalg.norm(b - a))
        n = max(2, int(length / 3.0))
        for t in (np.arange(n) + 0.5) / n:
            pts.append(a + t * (b - a))
            weights.append(rho * math.pi * d * d / 4.0 * length / n)
    used = sorted({m[0] for m in frame["members"]} | {m[1] for m in frame["members"]})
    for i in used:
        dn = frame["node_diameter"][i]
        pts.append(nodes[i])
        weights.append(0.6 * rho * math.pi / 6.0 * dn ** 3)
    mounts = [i for i, k in enumerate(frame["node_kind"]) if k != "surface" and i in used]
    for i in mounts:
        pts.append(nodes[i])
        weights.append(pads_g / len(mounts))
    mass = float(sum(weights))
    return points(mass, pts, weights)


def film_component(mass_g):
    """Heat-shrink film covering on the wireframe: spread like the shell surface."""
    return shell_component(mass_g)


KIT_PARTS = ROOT / "results/generative/frame_kit/kit_parts.json"
# Body drag area of the uncovered frame kit [cm^2], component build-up (Cd x frontal area, an estimate):
#   open gearbox (bulkheads, gears, motor) 30 cm^2 x 0.25 = 7.3, battery 7.5 x 0.9 = 6.7, flight controller
#   stack 2.5, receiver 0.4, GPS on the arch hub 1.0, front arch and hinge-line frame 3.5, tray edge 0.5, servos
#   and servo tray in the gearbox wake 2.0, boom rods and connectors 1.5, shoulder hardware 1.5; x 1.2 for
#   interference  ->  ~30 cm^2 (the film-covered wireframe was 15 cm^2).
#   Since the cage revision of 13 Dec: struts CF-TE 2 x 0.4, diagonals CF-NA 2 x 0.85, head rods (3 mm) NA-HD
#   2 x 0.65 and TE-HD 2 x 1.2 (frontal projection x 1.1), head 7.1 cm^2 x 0.3 = 2.1, antenna element and leads
#   0.9; x 1.2 = 11; less 3 for the receiver, the tray edge and part of the flight controller that now lie in the
#   wake of the head  ->  ~38 cm^2.
KIT_DRAG_AREA_CM2 = 38.0
# Side view of the head (KitHead, tools/freecad/build_frame_kit.py HEAD_OUTLINE): x, height, z of its middle [mm]
KIT_HEAD_SIDE = ((173.0, 27.4, 14.5), (183.0, 27.4, 14.5), (193.0, 25.9, 15.4), (203.0, 17.9, 14.6), (211.0, 7.9, 12.7),
                 (216.0, 0.0, 12.0))
# Dorsal fin of the frame kit (cad/bird3_airframe.FCStd, KitFin; tools/freecad/build_frame_kit.py FIN_OUTLINE): 0.5 mm
# CFRP trapezoid on the tail hub, 54.6 cm^2, 65 mm tall, centroid (layout frame) x -215.5, z 63.8 mm.  Without it the
# uncovered kit has almost no side area behind the centre of gravity: the simulator shows a spiral dive in the
# motor-off glide and a roll departure in the climb at the frequency limit (results/v3_comparison, docs/mechanism_v3.md).
KIT_FIN = {"area": 0.00546, "height": 0.065, "position_mm": (-215.5, 0.0, 63.8), "cross_flow_drag": 1.2}


KIT_GROUPS = (
    # (label in the budget, group, the CAD groups it sums)
    ("frame kit: carbon rods and tubes (cut to length)", "structure", ("Kit rods",)),
    ("frame kit: printed PA12 connectors, yokes and head frame", "structure", ("Kit connectors",)),
    ("frame kit: carbon tray, servo tray, brackets, clips, fin, TPU head", "structure", ("Kit trays",)),
    ("frame kit: screws, inserts, pins, pad and straps", "structure", ("Kit fasteners",)),
    ("tail axle, tail steering (pushrods, liners, guides, clips)", "controls", ("Tail axle", "Tail steering")),
    ("wiring harness: wires, plugs, XT60, ties, antenna mount (CAD lengths)", "power", ("Wiring",)),
)


def kit_components(path=KIT_PARTS):
    """The frame kit (tools/hinge_frame.py + tools/freecad/build_frame_kit.py, build_wiring.py): every part as a
    point mass at its CAD centroid, summed by group (masses from the CAD volumes in kit_parts.json; leads that
    come with a bought part, servo arms and the flight-controller board are part of the bought parts and carry no
    mass here).  Parts that move with a wing or an elevon (column "moving") belong to those links and are left
    out.  A part of a group that is not listed in KIT_GROUPS stops the tool: nothing is dropped silently."""
    parts = [p for p in json.loads(Path(path).read_text()) if p["mass_g"] > 0 and not p.get("moving")]
    rows, used = [], 0
    for label, group, prefixes in KIT_GROUPS:
        members = [p for p in parts if p["group"].startswith(prefixes)]
        if not members:
            continue
        used += len(members)
        weights = [p["mass_g"] for p in members]
        rows.append((label, group, points(float(sum(weights)), [p["centroid"] for p in members], weights)))
    if used != len(parts):
        missing = sorted({p["group"] for p in parts if not any(p["group"].startswith(prefixes) for _, _, prefixes in KIT_GROUPS)})
        raise SystemExit(f"kit_parts.json has parts in groups the mass budget does not know: {missing}")
    return rows


def combine(parts):
    mass = sum(p[0] for p in parts)
    centre = sum(p[0] * p[1] for p in parts) / mass
    inertia = np.zeros((3, 3))
    for m, c, i in parts:
        d = c - centre
        inertia += i + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return mass, centre, inertia


# ----------------------------------------------------------------------------------------- mass budget
# Positions: centred airframe frame [mm] (x forward, y left, plane of symmetry y = 0, z = body z).
# Mechanism frame -> centred frame: + (60, 0, 11.5) mm (crank axis 26 mm below the hinge axes at z 37.5).

MECHANISMS = {
    "A3": {
        "label": "concept A iteration 5 (dual crank, transverse gearbox, four-bar per wing; bought motor and pinion, "
                 "wire-EDM gears, bearings and built-up cranks)",
        "cad": "cad/bird3_flapping_mechanism.FCStd",
        "masses": "cad/bird3_mechanism_masses.json",
        "hinge_half_span": 22.0,
        "rocker_g": 2 * (4.835 + 0.917),      # 7075 rocker shafts + PA66 spar sockets (CAD)
        "rocker_x": (40.3, 105.0),            # centred x range of the rocker shafts
        "bars_g": 2 * 5.574, "anchor_g": 4.348,
        "motor_centre": (92.0, 0.0, 13.1), "motor_axis": "x",
    },
    "B2": {
        "label": "concept B iteration 4 (central crank, gears parallel to the body, plane crank; the same motor and pinion)",
        "cad": "cad/bird3b_inplane_mechanism.FCStd",
        "masses": "cad/bird3b_mechanism_masses.json",
        "hinge_half_span": 25.0,
        "rocker_g": 2 * (4.672 + 0.917),
        "rocker_x": (46.5, 72.0),
        "bars_g": 2 * 5.574, "anchor_g": 4.888,
        "motor_centre": (86.0, 0.0, 3.5), "motor_axis": "y",
    },
}
MECH_OFFSET = np.array([60.0, 0.0, 11.5])
BAR_X = (-73.0, 105.0)       # torsion bars from the anchor (mech x -133) to the front of the rocker shafts
ANCHOR_X = -71.0


def mechanism_parts(key):
    spec = MECHANISMS[key]
    masses = json.loads((ROOT / spec["masses"]).read_text())
    total = masses["total_without_enclosure_g"]
    by_name = {p["part"]: p["mass_g"] for p in masses["parts"]}
    if "RockerL" in by_name and "SparSocketL" in by_name:      # CAD values (material per part) when available
        spec = dict(spec, rocker_g=by_name["RockerL"] + by_name["RockerR"] + by_name["SparSocketL"] + by_name["SparSocketR"])
    if "TorsionBarStepL" in by_name:                            # dog-bone bars of the hardware revision
        spec = dict(spec, bars_g=by_name["TorsionBarStepL"] + by_name["TorsionBarStepR"])
    if "BarAnchor" in by_name:
        spec = dict(spec, anchor_g=by_name["BarAnchor"])
    com = np.array(masses["mass_centre_mm_mechanism_frame"], float) + MECH_OFFSET
    hy = spec["hinge_half_span"]
    parts = []
    motor_row = next((p for p in masses["parts"] if p["part"].startswith("motor")), None)
    motor_centre = spec["motor_centre"] if motor_row is None else tuple(np.array(motor_row["com_mm"], float) + MECH_OFFSET)
    motor_mass = MOTOR_MASS_G if motor_row is None else motor_row["mass_g"]
    if spec["motor_axis"] == "x":
        parts.append((MOTOR_LABEL, "drive", rod_x(motor_mass, motor_centre, MOTOR_LENGTH, MOTOR_DIAMETER)))
    else:
        parts.append((MOTOR_LABEL, "drive", cylinder_y(motor_mass, motor_centre, MOTOR_LENGTH, MOTOR_DIAMETER)))
    x0, x1 = spec["rocker_x"]
    for side, y in (("L", hy), ("R", -hy)):
        parts.append((f"rocker shaft + spar socket {side}", "mechanism",
                      rod_x(spec["rocker_g"] / 2, ((x0 + x1) / 2, y, HINGE_Z), x1 - x0, 7.0)))
        parts.append((f"Ti torsion bar {side} (3 mm x 170 mm active, 4 mm ends)", "mechanism",
                      rod_x(spec["bars_g"] / 2, ((BAR_X[0] + BAR_X[1]) / 2, y, HINGE_Z), BAR_X[1] - BAR_X[0], 3.0)))
    parts.append(("torsion-bar anchor", "mechanism", box(spec["anchor_g"], (ANCHOR_X, 0.0, HINGE_Z), (4.0, 2 * hy + 8, 10.0))))
    known_mass = sum(p[2][0] for p in parts)
    known_moment = sum(p[2][0] * p[2][1] for p in parts)
    core_mass = total - known_mass
    core_centre = (total * com - known_moment) / core_mass
    core_centre[1] = 0.0
    parts.append(("gearbox core (gears, cranks, pushrods, bulkheads, bearings, shafts, clips, pins)", "mechanism",
                  box(core_mass, core_centre, (40.0, 40.0, 34.0))))
    return parts, total, com


def layout_parts(battery_x, shell_mass_g, structure="wireframe", frame_path=None, film_g=2.0, pads_g=4.0, camera_g=0.0):
    """Everything outside the mechanism.  Sources and part classes in docs/mechanism_v3.md (layout)."""
    if structure == "kit":
        # The frame kit build as it is in cad/bird3_airframe.FCStd: battery strapped under the carbon tray on a
        # 3 mm pad, ESC and receiver in clips on the tray, BEC on foam tape, flight controller on standoffs, GPS on
        # the cradle of the front-arch hub, servos in the servo tray behind the rear bulkhead.
        components = json.loads(KIT_COMPONENTS.read_text())["components"]
        _, cad_battery_x = battery_slide()
        parts = []
        for name, (label, group, mass) in KIT_BOUGHT.items():
            entry = components[name]
            x0, y0, z0, x1, y1, z1 = entry["box"]
            centre = list(entry["centre"])
            if name == "Battery":
                centre[0] += battery_x - cad_battery_x          # the pack slides in its straps
            parts.append((label, group, box(mass, centre, (x1 - x0, y1 - y0, z1 - z0))))
        if camera_g > 0:
            parts.append((f"camera on the ears of the knees ({camera_g:g} g, not in the CAD)", "payload",
                          box(camera_g, CAMERA_CENTRE, CAMERA_SIZE)))
        return parts + kit_components()
    parts = [
        ("battery 3S 1300 mAh LiPo (75 x 34 x 22 mm, 105 g class)", "power", box(105.0, (battery_x, 0.0, -29.0), (75.0, 34.0, 22.0))),
        ("ESC 20 A BLHeli (30 x 18 x 5 mm)", "power", box(4.5, (96.0, 0.0, -6.5), (30.0, 18.0, 5.0))),
        ("flight controller 20 x 20 mm class on grommets (27 x 27 x 10 mm)", "avionics", box(9.0, (128.0, 0.0, -6.0), (27.0, 27.0, 10.0))),
        ("receiver ELRS 2.4 GHz nano (18 x 12 x 4 mm)", "avionics", box(1.5, (154.0, 0.0, -5.0), (18.0, 12.0, 4.0))),
        ("GPS + compass M10 class (18 x 18 x 7 mm)", "avionics", box(4.0, (140.0, 0.0, 32.5), (18.0, 18.0, 7.0))),
        ("tail servo L, 6 g digital micro (23 x 12 x 22 mm)", "controls", box(6.0, (18.0, 7.2, 3.0), (23.0, 12.0, 22.0))),
        ("tail servo R, 6 g digital micro (23 x 12 x 22 mm)", "controls", box(6.0, (18.0, -7.2, 3.0), (23.0, 12.0, 22.0))),
        ("tail pushrods 0.8 mm steel in PTFE tubes (2 x 170 mm)", "controls", rod_x(2.0, (-60.0, 0.0, 5.0), 170.0, 3.0)),
        ("wiring harness, connectors, XT30, heat shrink", "power", box(11.0, (75.0, 0.0, -8.0), (120.0, 20.0, 10.0))),
        ("tail mount + tail servo horns", "structure", box(6.0, (-140.0, 0.0, 22.0), (20.0, 12.0, 10.0))),
    ]
    if structure == "shell":
        parts += [
            ("keel plate (1.5 mm CFRP, lightened)", "structure", keel_component(17.0)),
            ("outer shell (FDM LW-PLA 0.8 mm, magnets, inserts)", "shell", shell_component(shell_mass_g)),
        ]
    else:
        parts.append(("generative wireframe frame (PA12 MJF, incl. mount pads)", "structure",
                      frame_component(frame_path, pads_g)))
        if film_g > 0:
            parts.append(("heat-shrink film covering (~25 g/m^2)", "shell", film_component(film_g)))
    return parts


def wing_and_tail_mass(base):
    total = 0.0
    moment = np.zeros(3)
    for link in base["links"]:
        if link["name"] == "dummy":
            continue
        # The link CoM in the body frame needs the joint transform; mass only is needed here, the x position of the
        # wings and the tail is taken from bird2's analysis (wings x 34.5 mm, tail x -297 mm, both z ~ joint).
        total += link["mass"] * 1000.0
    return total


def body_frame_link_positions(airframe):
    """Body-frame CoM of every child link (joint origin + joint rotation applied to the link CoM)."""
    out = {}
    for link in airframe["links"]:
        joint = link.get("joint")
        if not joint:
            continue
        roll, pitch, yaw = joint.get("rpy", [0, 0, 0])
        cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
        rotation = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                             [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                             [-sp, cp * sr, cp * cr]])
        out[link["name"]] = (link["mass"], np.array(joint["xyz"]) + rotation @ np.array(link["com"]))
    return out


# ----------------------------------------------------------------------------------------- airframe


def build(key, base, battery_x=None, shell_mass_g=34.0, cg_target_x=CG_TARGET_X, structure="wireframe",
          frame_path=None, film_g=2.0, pads_g=4.0, camera_g=0.0):
    spec = MECHANISMS[key]
    airframe = copy.deepcopy(base)
    hy = spec["hinge_half_span"]
    if structure == "kit" and cg_target_x == CG_TARGET_X:
        cg_target_x = CG_TARGET_X_KIT

    # Wings and elevons: mass properties of the CAD parts (link frames as bird2's), cambered-plate wing section,
    # tail servos as built.
    if structure == "kit" and not WINGS_TAIL_MASS.is_file():
        raise FileNotFoundError(f"Missing moving-link mass export: {WINGS_TAIL_MASS}")
    if WINGS_TAIL_MASS.exists():
        cad_links = json.loads(WINGS_TAIL_MASS.read_text())
        for link in airframe["links"]:
            cad = cad_links.get(link["name"])
            if structure == "kit" and link.get("joint") and not cad:
                raise ValueError(f"No CAD mass properties for {link['name']}")
            if cad:
                link["mass"] = cad["mass"]
                link["com"] = cad["com"]
                link["inertia"] = cad["inertia"]
                link["_mass_source"] = f"CAD {cad['group']} ({WINGS_TAIL_MASS.relative_to(ROOT).as_posix()})"
    for surface in airframe["surfaces"]:
        if surface["role"] == "wing":
            surface["section"].update(CAMBERED_PLATE_4)
            surface["section"]["_source"] = "4 % cambered ribs (CAD wing), tools/wing_study.py 'cambered plate 4 %'"
    for control in airframe["controls"]:
        if control["joint"] in ("joint_8", "joint_10"):
            control["servo"].update(TAIL_SERVO)

    # Wing hinges at the shoulders of the new mechanism.
    for link in airframe["links"]:
        joint = link.get("joint")
        if joint and joint["name"] == "joint_4":
            joint["xyz"] = [joint["xyz"][0], round((BODY_Y + hy) / 1000.0, 6), HINGE_Z / 1000.0]
        if joint and joint["name"] == "joint_6":
            joint["xyz"] = [joint["xyz"][0], round((BODY_Y - hy) / 1000.0, 6), HINGE_Z / 1000.0]
    children = body_frame_link_positions(airframe)
    child_mass = sum(m for m, _ in children.values()) * 1000.0
    child_moment_x = sum(m * 1000.0 * c[0] * 1000.0 for m, c in children.values())

    mech_parts, mech_total, mech_com = mechanism_parts(key)

    def fuselage(bx):
        parts = [(n, g, p) for n, g, p in mech_parts] + layout_parts(bx, shell_mass_g, structure, frame_path, film_g, pads_g,
                                                                    camera_g)
        return parts, combine([p for _, _, p in parts])

    if battery_x is None:
        # Solve the battery x for the CG target (linear in battery_x).
        # With the frame kit the battery can only slide while both straps stay over it (BATTERY_SLIDE).
        lo, hi = BATTERY_SLIDE if structure == "kit" else (70.0, 125.0)
        def cg(bx):
            _, (m, c, _) = fuselage(bx)
            return (m * c[0] + child_moment_x) / (m + child_mass)
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            if cg(mid) < cg_target_x:
                lo = mid
            else:
                hi = mid
        battery_x = round(0.5 * (lo + hi), 1)
    parts, (mass, centre, inertia) = fuselage(battery_x)

    dummy = airframe["links"][0]
    assert dummy["name"] == "dummy"
    dummy["mass"] = round(mass / 1000.0, 6)
    dummy["com"] = [round(centre[0] / 1000.0, 6), round((centre[1] + BODY_Y) / 1000.0, 6), round(centre[2] / 1000.0, 6)]
    si = inertia * 1e-9   # g mm^2 -> kg m^2
    dummy["inertia"] = {"ixx": float(f"{si[0, 0]:.6g}"), "iyy": float(f"{si[1, 1]:.6g}"), "izz": float(f"{si[2, 2]:.6g}"),
                        "ixy": float(f"{si[0, 1]:.6g}"), "ixz": float(f"{si[0, 2]:.6g}"), "iyz": float(f"{si[1, 2]:.6g}")}

    # Body aerodynamics from the shell.
    sections, _ = shell_sections()
    areas = [section_area(w, zb, zt, r) for _, w, zb, zt, r in sections]
    largest = max(areas)
    body = airframe["body"]
    if structure == "kit":
        body["drag_area"] = [round(KIT_DRAG_AREA_CM2 * 1e-4, 6), 0.0, 0.010]
    else:
        drag_factor = {"shell": 1.0, "wireframe": 1.25 if film_g > 0 else 5.0}[structure]
        body["drag_area"] = [round(drag_factor * BODY_DRAG_COEFFICIENT * largest * 1e-6, 6), 0.0, 0.010]
    body["drag_point"] = [0.03, BODY_Y / 1000.0, 0.004]
    if structure == "kit":
        fx, fy, fz = KIT_FIN["position_mm"]
        body["fin"] = {"_source": "frame kit dorsal fin (KitFin, tools/freecad/build_frame_kit.py)",
                       "area": KIT_FIN["area"], "height": KIT_FIN["height"],
                       "position": [fx / 1000.0, round((fy + BODY_Y) / 1000.0, 6), fz / 1000.0],
                       "cross_flow_drag": KIT_FIN["cross_flow_drag"]}
    keel = body["keel"]
    keel["slice_length"] = 0.02
    keel["plane_y"] = BODY_Y / 1000.0
    keel["potential_factor"] = 0.35
    keel["vortex_factor"] = 1.2       # cross-flow drag of a rounded (elliptic) section instead of a flat plate's 1.8
    stations = []
    for x in np.arange(sections[0, 0] + 10.0, sections[-1, 0], 20.0):
        _, zb, zt, _ = interpolate_section(sections, x)
        height = zt - zb
        middle = (zt + zb) / 2.0
        if structure == "kit":
            # side area of the uncovered kit: the gearbox enclosure and the battery are solid, the avionics on the
            # tray partly, the open boom hardly; in front of the tray only the head (its own outline)
            solidity = 1.0 if 20.0 <= x <= 128.0 else (0.4 if 128.0 < x <= 165.0 else (0.15 if x < 20.0 else 0.0))
            height *= solidity
            head_x = [row[0] for row in KIT_HEAD_SIDE]
            if head_x[0] <= x <= head_x[-1]:
                height = float(np.interp(x, head_x, [row[1] for row in KIT_HEAD_SIDE]))
                middle = float(np.interp(x, head_x, [row[2] for row in KIT_HEAD_SIDE]))
        stations.append([round(x / 1000.0, 4), round(height / 1000.0, 6), round(middle / 1000.0, 6)])
    keel["stations"] = stations
    keel["head_hinge_x"] = 0.16

    # Mechanism.
    drive = airframe["drive"]
    if key == "A3":
        drive["layout"] = "dual_crank"
        drive.pop("plane_crank", None)
        drive["four_bar"] = {
            "_source": "cad/bird3_flapping_mechanism.FCStd, spreadsheet Params (concept A iteration 5)",
            "design": "explicit",
            "crank_radius": 0.0068404029,
            "coupler_length": 0.0224731198,
            "rocker_length": 0.02,
            "hinge_u": 0.0135,
            "hinge_v": 0.026,
            "branch": -1,
            "lever_angle": round(math.radians(-171.5346149), 10),
        }
    else:
        drive["layout"] = "plane_crank"
        drive.pop("four_bar", None)
        drive["plane_crank"] = {
            "_source": "cad/bird3b_inplane_mechanism.FCStd, spreadsheet Params (concept B iteration 4)",
            "design": "explicit",
            "crank_radius": 0.006874817,
            "pin_offset": 0.0035,
            "coupler_length": 0.028,
            "rocker_length": 0.02,
            "lever_x": 0.0,
            "hinge_y": 0.025,
            "hinge_z": 0.026,
            "branch": 1,
            "lever_angle": round(math.radians(170.345787), 10),
        }
    drive["motor"].update(MOTOR)
    drive["motor"]["gear_ratio"] = round(GEAR_RATIO[key], 4)
    drive["motor"]["_source"] = "Hacker A10-9L (97100009); gears: docs/mechanism_v3.md"
    drive["linkage"]["spring_stiffness"] = 2.0582       # Ti-6Al-4V bars 3.0 mm x 170 mm active, G = 44 GPa
    drive["linkage"]["spring_rest_angle"] = round(math.radians(-16.0), 6)
    # Normal kit limit. See the current results/linkage reports for the limit climb;
    # the 16 Hz command used by the comparison is a separate numerical stress case.
    drive["speed_control"]["max_frequency"] = 10.5
    drive["battery"] = {"enabled": True, "cells": 3, "capacity_mah": 1300.0, "internal_resistance": 0.03,
                        "initial_charge": 0.95, "cutoff_cell_voltage": 3.3}
    # v3 airframes fly with the full v3 physics by default (bird2 keeps v2's quasi-steady model for the regression).
    # Shed-vortex core 0.3 chord instead of 0.15: at the 11.5 Hz frequency limit the wings pass close to their own
    # last wake rows and the thin cores gave intermittent induced-velocity spikes (airspeed jumps of 2-3 m/s in one
    # step, then a roll departure); 0.3 removes most of them without changing cruise power (docs/physics_model.md).
    # max_induced_speed 3 m/s caps what the shed wake induces at a strip: removes the remaining spikes (cruise power
    # changes by 0.2 %; the 10.5 Hz climb becomes smooth).
    airframe["aero"]["wake"] = {"enabled": True, "wake_core_chord_fraction": 0.3, "max_induced_speed": 3.0}
    airframe["aero"]["dynamic_stall"] = True
    airframe["aero"]["pitch_rate_effects"] = True

    name = "bird3" if key == "A3" else "bird3b"
    airframe["name"] = name
    total_mass = mass + child_mass
    cg_x = (mass * centre[0] + child_moment_x) / total_mass
    if structure == "kit":
        airframe["_layout"] = {
            "battery_x_mm": battery_x,  # pack datum in the straps, not the centroid of the asymmetric case
            "battery_slide_mm": list(BATTERY_SLIDE),
            "target_cg_x_mm": cg_target_x,
            "cg_x_mm": round(cg_x, 3),
            "mass_g": round(total_mass, 3),
            "camera_g": camera_g,
        }
    airframe["description"] = (
        f"v3 ornithopter: bird2's wing and tail planforms (CAD wings: carbon spar, root rib and one diagonal, five "
        f"printed 4 % aerofoil ribs, sewn ripstop sail, two-point root; CAD elevons) on the v3 mechanism "
        f"{spec['label']} ({spec['cad']}), motor Hacker A10-9L, "
        f"shoulders at y = +-{hy:.0f} mm, centric crank-rocker (stroke -16..+24 deg, equal down/up time), "
        f"gear ratio {drive['motor']['gear_ratio']}, Ti torsion-bar hinge springs 2.06 N m/rad relaxed at -16 deg, "
        + (f"bird-shaped FDM shell (cad/bird3_airframe.FCStd)" if structure == "shell" else
           "frame kit: carbon longerons, carbon rods and tubes, PA12 connectors, TPU head and harness "
           "(front arch, tail boom), a carbon avionics tray under the gearbox (tools/hinge_frame.py, "
           "cad/bird3_airframe.FCStd group FrameKit), uncovered" if structure == "kit" else
           f"generative wireframe frame (tools/wireframe_frame.py, cad/bird3_airframe.FCStd)"
           + (" with heat-shrink film covering" if film_g > 0 else " without covering"))
        + (f", {camera_g:g} g camera" if camera_g > 0 and structure == "kit" else "")
        + f", 3S 1300 mAh battery at x = {battery_x:.1f} mm.  "
        f"Mass {total_mass:.1f} g, centre of gravity x = {cg_x:.1f} mm.  Built by tools/make_bird3_airframes.py; "
        f"trims by tools/compare_v2_v3.py --write-trims (design speed 9.5 m/s).")
    budget = {"key": key, "name": name, "battery_x": battery_x, "parts": parts, "children": children,
              "structure": structure, "drag_area": body["drag_area"][0],
              "fuselage_mass_g": mass, "fuselage_centre_mm": centre, "total_mass_g": total_mass, "cg_x_mm": cg_x,
              "body_largest_section_mm2": largest, "mechanism_total_g": mech_total, "mechanism_com": mech_com,
              "cg_target_x": cg_target_x}
    return airframe, budget


def budget_markdown(budgets, shell_mass_g):
    lines = ["# bird3 / bird3b mass budget and centre of gravity", "",
             "Generated by `tools/make_bird3_airframes.py`.  Centred airframe frame in mm: x forward from the body",
             "origin (bird2's frame), y left of the plane of symmetry, z up (body z).  Bought parts carry the catalogue",
             "masses of the products named (MOTOR and KIT_BOUGHT in the tool); weigh the parts you buy and rerun it.", "",
             "The battery x setting is the CAD pack datum in the straps. The x column lists mass centroids: the "
             "battery case centroid is slightly ahead of the datum. Whole-aircraft CG includes the moving links at "
             "zero joint angles. Body inertia uses the kit part centroids and simplified component solids.", ""]
    for b in budgets:
        lines += [f"## {b['name']} ({MECHANISMS[b['key']]['label']})", "",
                  "| part | group | mass [g] | x | y | z |", "|---|---|---:|---:|---:|---:|"]
        for name, group, (m, c, _) in b["parts"]:
            lines.append(f"| {name} | {group} | {m:.1f} | {c[0]:.1f} | {c[1]:.1f} | {c[2]:.1f} |")
        fc = b["fuselage_centre_mm"]
        lines.append(f"| **fuselage link total** | | **{b['fuselage_mass_g']:.1f}** | {fc[0]:.1f} | {fc[1]:.1f} | {fc[2]:.1f} |")
        for link, (m, c) in b["children"].items():
            lines.append(f"| {link} (wing / elevon link, CAD mass properties) | moving | {m * 1000:.2f} | {c[0] * 1000:.1f} | "
                         f"{c[1] * 1000 - BODY_Y:.1f} | {c[2] * 1000:.1f} |")
        target = b.get("cg_target_x", CG_TARGET_X)
        band = "on target" if abs(b["cg_x_mm"] - target) <= 0.5 else "off target"
        lines += ["", f"Aircraft: **{b['total_mass_g']:.1f} g**, centre of gravity **x = {b['cg_x_mm']:.2f} mm** "
                  f"(target {target:.1f} mm: {band}; bird2 flies at {CG_TARGET_X:.0f} mm), battery setting x = "
                  f"{b['battery_x']:.1f} mm.  "
                  f"Mechanism (CAD, with bearings, shafts, clips and pins): {b['mechanism_total_g']:.1f} g.", ""]
        if band == "off target":
            lines += [f"The battery is at an end of its strap range (x {BATTERY_SLIDE[0]:g} .. {BATTERY_SLIDE[1]:g} mm), so the CG cannot reach the "
                      f"target; the airframe is trimmed and flown at this CG (results/v3_comparison).", ""]
        elif b["structure"] == "kit":
            lines += [f"Pack slide limits: {BATTERY_SLIDE[0]:.1f} to {BATTERY_SLIDE[1]:.1f} mm. "
                      "The flight checks are for this setting, not for the entire slide range.", ""]
    lines += [f"Structure: {budgets[0]['structure']}; body drag area {budgets[0]['drag_area'] * 1e4:.1f} cm^2 "
              f"(component build-up estimate, see KIT_DRAG_AREA_CM2 in tools/make_bird3_airframes.py).", ""]
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--base", type=Path, default=ROOT / "airframes/bird2/airframe.json")
    parser.add_argument("--shell-mass", type=float, default=34.0, help="outer shell mass [g] (CAD value, LW-PLA)")
    parser.add_argument("--structure", choices=["kit", "wireframe", "shell"], default="kit")
    parser.add_argument("--frame", type=Path, default=ROOT / "results/generative/wireframe/wireframe/frame.json")
    parser.add_argument("--film", type=float, default=2.0, help="film covering mass on the wireframe [g]; 0 = bare")
    parser.add_argument("--pads", type=float, default=1.8,
                        help="mount pads of the wireframe frame [g] (CAD: 25.7 g frame - 23.9 g lattice)")
    parser.add_argument("--cg", type=float, default=CG_TARGET_X, help="CG target, body x [mm]")
    parser.add_argument("--camera", type=float, default=0.0,
                        help="mass of a camera on the ears of the knees [g] (kit only; the CAD has the mount, no camera)")
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--keep-trims-from", type=Path, nargs="*", default=None,
                        help="existing airframe files whose controller/launch trims are kept (same name)")
    args = parser.parse_args()
    base = json.loads(args.base.read_text())
    budgets = []
    for key, folder in (("A3", "bird3"), ("B2", "bird3b")):
        airframe, budget = build(key, base, shell_mass_g=args.shell_mass, cg_target_x=args.cg, structure=args.structure,
                                 frame_path=args.frame, film_g=args.film, pads_g=args.pads, camera_g=args.camera)
        budgets.append(budget)
        out = ROOT / "airframes" / folder / "airframe.json"
        if args.keep_trims_from:
            for path in args.keep_trims_from:
                old = json.loads(Path(path).read_text())
                if old.get("name") == airframe["name"]:
                    airframe["controller"] = old["controller"]
                    airframe["launch"] = old["launch"]
        if not args.dry_run:
            out.parent.mkdir(parents=True, exist_ok=True)
            out.write_text(json.dumps(airframe, indent=1) + "\n")
            print(f"written {out}")
        print(f"{airframe['name']}: {budget['total_mass_g']:.1f} g, CG x {budget['cg_x_mm']:.2f} mm, battery x "
              f"{budget['battery_x']:.1f} mm, fuselage {budget['fuselage_mass_g']:.1f} g at "
              f"{np.round(budget['fuselage_centre_mm'], 1)}")
    text = budget_markdown(budgets, args.shell_mass)
    if not args.dry_run:
        path = ROOT / "results/layout/mass_budget.md"
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
        print(f"written {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
