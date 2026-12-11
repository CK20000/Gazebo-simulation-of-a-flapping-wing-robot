#!/usr/bin/env python3
"""Measures the wing and tail planforms and the side view of the fuselage on the STL meshes and
writes the C++ data header.

    python tools/extract_planform.py            # rewrites core/include/ornithopter/bird2_planform_data.hpp
    python tools/extract_planform.py --check    # only prints the measurements

Method: every mesh is projected onto the plane of interest and cut by scan lines.  On each scan
line the intervals covered by the triangles are merged, so overlapping parts (membrane, spars,
battens, upper and lower faces) are counted once.  A slice of a surface is then described by its
covered area (chord = area / slice width) and by the centroid of that area, which places the chord
correctly even where a thin rod reaches far ahead of the surface (the stems of the tail halves).

Mesh frames (as in models/bird2/model.sdf): x chordwise (towards the nose), y up, z spanwise;
left parts (link_4, link_8) extend to -z, right parts (link_6, link_10) to +z.  The fixed parts of
the fuselage are placed with the poses of their visuals in link `dummy`.
"""

from __future__ import annotations

import argparse
import math
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
MODEL_SDF = REPO_ROOT / "models" / "bird2" / "model.sdf"
MESH_DIR = REPO_ROOT / "models" / "bird2" / "meshes"
HEADER_PATH = REPO_ROOT / "core" / "include" / "ornithopter" / "bird2_planform_data.hpp"

WING_SLICES = 32
TAIL_SLICES = 24
ROWS_PER_SLICE = 12
KEEL_SLICE_LENGTH = 0.02

Point3 = tuple[float, float, float]
Triangle = tuple[Point3, Point3, Point3]


def load_stl(path: Path) -> list[Triangle]:
    """Binary or ASCII STL -> list of triangles (three xyz tuples each)."""
    data = path.read_bytes()
    if len(data) >= 84:
        count = struct.unpack_from("<I", data, 80)[0]
        if 84 + 50 * count == len(data):
            triangles = []
            for index in range(count):
                values = struct.unpack_from("<12f", data, 84 + 50 * index)
                triangles.append((values[3:6], values[6:9], values[9:12]))
            return triangles
    vertices = []
    for line in data.decode("ascii", errors="ignore").splitlines():
        parts = line.split()
        if len(parts) == 4 and parts[0] == "vertex":
            vertices.append((float(parts[1]), float(parts[2]), float(parts[3])))
    return [tuple(vertices[i:i + 3]) for i in range(0, len(vertices) - 2, 3)]


def covered_intervals(triangles_2d: list, position: float) -> list[tuple[float, float]]:
    """Merged intervals of the first coordinate covered on the scan line second coordinate = position."""
    intervals = []
    for triangle in triangles_2d:
        low = min(point[1] for point in triangle)
        high = max(point[1] for point in triangle)
        if position < low or position > high or high - low < 1e-12:
            continue
        crossings = []
        for start, end in ((triangle[0], triangle[1]), (triangle[1], triangle[2]), (triangle[2], triangle[0])):
            if abs(end[1] - start[1]) < 1e-15:
                continue
            fraction = (position - start[1]) / (end[1] - start[1])
            if -1e-12 <= fraction <= 1.0 + 1e-12:
                crossings.append(start[0] + fraction * (end[0] - start[0]))
        if len(crossings) >= 2 and max(crossings) - min(crossings) > 1e-9:
            intervals.append((min(crossings), max(crossings)))
    intervals.sort()
    merged: list[tuple[float, float]] = []
    for begin, finish in intervals:
        if merged and begin <= merged[-1][1] + 1e-9:
            merged[-1] = (merged[-1][0], max(merged[-1][1], finish))
        else:
            merged.append((begin, finish))
    return merged


def slice_cover(triangles_2d: list, low: float, high: float) -> dict:
    """Mean covered length, centroid and extent of the cover between two scan positions."""
    nearby = [t for t in triangles_2d if max(p[1] for p in t) >= low and min(p[1] for p in t) <= high]
    length_sum = 0.0
    moment_sum = 0.0
    smallest = math.inf
    largest = -math.inf
    for row in range(ROWS_PER_SLICE):
        position = low + (high - low) * (row + 0.5) / ROWS_PER_SLICE
        for begin, finish in covered_intervals(nearby, position):
            length_sum += finish - begin
            moment_sum += 0.5 * (finish * finish - begin * begin)
            smallest = min(smallest, begin)
            largest = max(largest, finish)
    covered = length_sum / ROWS_PER_SLICE
    return {
        "covered": covered,
        "centroid": moment_sum / length_sum if length_sum > 0.0 else 0.0,
        "min": smallest if length_sum > 0.0 else 0.0,
        "max": largest if length_sum > 0.0 else 0.0,
    }


def measure_surface(triangles: list[Triangle], span_sign: float, slices: int) -> dict:
    """Planform slices of one surface.  `span_sign`: -1 when the surface extends to -z, +1 for +z."""
    flat = [tuple((vertex[0], span_sign * vertex[2]) for vertex in triangle) for triangle in triangles]
    span_length = max(point[1] for triangle in flat for point in triangle)
    rows = []
    total_area = 0.0
    for index in range(slices):
        low = span_length * index / slices
        high = span_length * (index + 1) / slices
        cover = slice_cover(flat, low, high)
        chord = cover["covered"]
        total_area += chord * (high - low)
        rows.append({
            "span_fraction": (index + 0.5) / slices,
            "chord": chord,
            "true_leading_edge": cover["max"],
            # Leading edge of the rectangle with the same area and the same chordwise centroid.
            "leading_edge": cover["centroid"] + 0.5 * chord if chord > 0.0 else 0.0,
            "outline_chord": cover["max"] - cover["min"],
        })

    # Height of the surface along the span (dihedral): line through the triangle centroids,
    # weighted with their planform area, so the skin counts and thin rods hardly do.
    weight_sum = mean_s = mean_y = 0.0
    samples = []
    for triangle, projected in zip(triangles, flat):
        (x1, s1), (x2, s2), (x3, s3) = projected
        weight = abs((x2 - x1) * (s3 - s1) - (x3 - x1) * (s2 - s1)) / 2.0
        centre_s = (s1 + s2 + s3) / 3.0
        centre_y = (triangle[0][1] + triangle[1][1] + triangle[2][1]) / 3.0
        samples.append((weight, centre_s, centre_y))
        weight_sum += weight
        mean_s += weight * centre_s
        mean_y += weight * centre_y
    mean_s /= weight_sum
    mean_y /= weight_sum
    slope = (sum(w * (s - mean_s) * (y - mean_y) for w, s, y in samples) /
             sum(w * (s - mean_s) ** 2 for w, s, y in samples))
    return {
        "span_length": span_length,
        "rows": rows,
        "projected_area": total_area,
        "height_slope": slope,
        "root_height": mean_y - slope * mean_s,
    }


def rotation_from_rpy(roll: float, pitch: float, yaw: float) -> list[list[float]]:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def fuselage_triangles() -> tuple[list[Triangle], list[str]]:
    """All fixed parts of link `dummy` in the body frame, from the visuals of model.sdf."""
    model = ET.parse(MODEL_SDF).getroot().find("model")
    body = next(link for link in model.findall("link") if link.get("name") == "dummy")
    triangles: list[Triangle] = []
    names = []
    for visual in body.findall("visual"):
        pose = [float(value) for value in (visual.findtext("pose") or "0 0 0 0 0 0").split()]
        uri = visual.findtext("geometry/mesh/uri")
        if uri is None:
            continue
        mesh_name = uri.rsplit("/", 1)[-1]
        names.append(mesh_name)
        matrix = rotation_from_rpy(pose[3], pose[4], pose[5])
        for triangle in load_stl(MESH_DIR / mesh_name):
            placed = []
            for vertex in triangle:
                placed.append(tuple(
                    pose[axis] + sum(matrix[axis][k] * vertex[k] for k in range(3)) for axis in range(3)
                ))
            triangles.append(tuple(placed))
    return triangles, names


def measure_keel(triangles: list[Triangle]) -> dict:
    """Side view (body x-z) of the fuselage, cut into slices along x."""
    # scan lines run along z at fixed x: first coordinate z, second coordinate x
    side = [tuple((vertex[2], vertex[0]) for vertex in triangle) for triangle in triangles]
    x_min = min(point[1] for triangle in side for point in triangle)
    x_max = max(point[1] for triangle in side for point in triangle)
    count = max(1, round((x_max - x_min) / KEEL_SLICE_LENGTH))
    length = (x_max - x_min) / count
    rows = []
    for index in range(count):
        low = x_min + index * length
        cover = slice_cover(side, low, low + length)
        rows.append({"x": low + 0.5 * length, "height": cover["covered"], "z": cover["centroid"]})
    return {"rows": rows, "slice_length": length, "area": sum(row["height"] for row in rows) * length}


def format_array(values: list[float], per_line: int = 8, digits: int = 6) -> str:
    lines = []
    for start in range(0, len(values), per_line):
        chunk = values[start:start + per_line]
        lines.append("    " + ", ".join(f"{value:.{digits}f}" for value in chunk))
    return ",\n".join(lines)


def median(values: list[float]) -> float:
    ordered = sorted(values)
    return ordered[len(ordered) // 2]


def build_header(left_wing: dict, right_wing: dict, left_tail: dict, right_tail: dict, keel: dict,
                 keel_parts: list[str]) -> str:
    # Both wings share one chord table (mean of the two meshes); same for the tail halves.
    wing_rows = [
        {"span_fraction": a["span_fraction"], "chord": 0.5 * (a["chord"] + b["chord"])}
        for a, b in zip(left_wing["rows"], right_wing["rows"])
    ]
    tail_rows = [
        {
            "span_fraction": a["span_fraction"],
            "chord": 0.5 * (a["chord"] + b["chord"]),
            "leading_edge": 0.5 * (a["leading_edge"] + b["leading_edge"]),
        }
        for a, b in zip(left_tail["rows"], right_tail["rows"])
    ]
    wing_span = 0.5 * (left_wing["span_length"] + right_wing["span_length"])
    tail_span = 0.5 * (left_tail["span_length"] + right_tail["span_length"])
    dihedral_slope = 0.5 * (left_wing["height_slope"] + right_wing["height_slope"])
    root_height = 0.5 * (left_wing["root_height"] + right_wing["root_height"])
    # The leading edge of the wings is a straight spar: the typical foremost point of the slices.
    left_leading_edge = median([row["true_leading_edge"] for row in left_wing["rows"] if row["chord"] > 0.0])
    right_leading_edge = median([row["true_leading_edge"] for row in right_wing["rows"] if row["chord"] > 0.0])
    wing_projected = 0.5 * (left_wing["projected_area"] + right_wing["projected_area"])
    wing_area = wing_projected * math.sqrt(1.0 + dihedral_slope * dihedral_slope)
    tail_area = 0.5 * (left_tail["projected_area"] + right_tail["projected_area"])

    # Tables with explicit end points: chord continues to the root value at 0 and to zero at the tip.
    wing_fractions = [0.0] + [row["span_fraction"] for row in wing_rows] + [1.0]
    wing_chords = [wing_rows[0]["chord"]] + [row["chord"] for row in wing_rows] + [0.0]
    tail_table = (
        [{"span_fraction": 0.0, "chord": tail_rows[0]["chord"], "leading_edge": tail_rows[0]["leading_edge"]}]
        + tail_rows
        + [{"span_fraction": 1.0, "chord": 0.0, "leading_edge": tail_rows[-1]["leading_edge"]}]
    )
    tail_block = ",\n".join(
        f"    {{{row['span_fraction']:.6f}, {row['chord']:.6f}, {row['leading_edge']:.6f}}}" for row in tail_table
    )
    keel_block = ",\n".join(
        f"    {{{row['x']:.6f}, {row['height']:.6f}, {row['z']:.6f}}}" for row in keel["rows"]
    )
    dihedral_degrees = math.degrees(math.atan(dihedral_slope))

    return f"""// Planform of the bird2 wings and tail halves and side view of the fuselage, measured on the
// meshes in models/bird2/meshes.
//
// GENERATED by tools/extract_planform.py - do not edit by hand, run the tool again instead.
// Each row is one slice of the projected mesh: overlapping parts are counted once, chord = covered
// area / slice width, and the leading edge is that of the rectangle with the same area and the same
// centroid as the slice.
//
// Surface coordinates are in the frame of the link that carries the surface:
//   x = chordwise (towards the nose), y = up, z = spanwise (left parts extend to -z, right parts to +z).
#pragma once

#include <array>

namespace ornithopter {{
namespace bird2_data {{

struct PlanformRow {{
  double span_fraction;  ///< 0 at the hinge end .. 1 at the tip
  double chord;          ///< [m]
  double leading_edge;   ///< link x of the leading edge [m]
}};

// ---------------------------------------------------------------------------------------------------- wings
/// Span coordinate (link z) covered by a wing, root to tip [m].
inline constexpr double kWingSpanLength = {wing_span:.6f};
/// The wing surface rises towards the tip: d(link y)/d(span coordinate) ({dihedral_degrees:.2f} deg of dihedral at rest).
inline constexpr double kWingDihedralSlope = {dihedral_slope:.6f};
/// Link y of the wing mid-surface at the root [m].
inline constexpr double kWingRootHeight = {root_height:.6f};
/// Leading edge (straight spar) of the left wing in link_4 and of the right wing in link_6 [m].
inline constexpr double kLeftWingLeadingEdge = {left_leading_edge:.6f};
inline constexpr double kRightWingLeadingEdge = {right_leading_edge:.6f};
/// Planform area of one wing measured on the mesh [m^2] (projected area / cos(dihedral)).
inline constexpr double kWingMeshArea = {wing_area:.6f};

/// Chord distribution of one wing (identical for both wings).
inline constexpr std::array<double, {len(wing_fractions)}> kWingSpanFraction = {{
{format_array(wing_fractions)}}};
inline constexpr std::array<double, {len(wing_chords)}> kWingChord = {{
{format_array(wing_chords)}}};

// ------------------------------------------------------------------------------------------------ tail halves
/// Span coordinate (link z) covered by one tail half, hinge pin to tip [m].
inline constexpr double kTailSpanLength = {tail_span:.6f};
/// Planform area of one tail half measured on the mesh [m^2].
inline constexpr double kTailMeshArea = {tail_area:.6f};
/// The chords below are exact slice areas, so no further scaling is needed.
inline constexpr double kTailChordScale = 1.0;

inline constexpr std::array<PlanformRow, {len(tail_table)}> kTailPlanform = {{{{
{tail_block},
}}}};

// ------------------------------------------------------------------------------------------- fuselage (keel)
/// The fuselage of bird2 is a flat plate in the plane of symmetry with a bird-shaped outline; the
/// gearbox frame and the hinge blocks sit on it.  Side view of all fixed parts
/// ({", ".join(keel_parts)}), cut into slices along body x.
struct KeelRow {{
  double x;       ///< body x of the slice centre [m]
  double height;  ///< lateral (side-view) height of the parts in the slice [m]
  double z;       ///< body z of the centroid of that height [m]
}};
/// Length of one slice along body x [m].
inline constexpr double kKeelSliceLength = {keel["slice_length"]:.6f};
inline constexpr std::array<KeelRow, {len(keel["rows"])}> kKeelSilhouette = {{{{
{keel_block},
}}}};

}}  // namespace bird2_data
}}  // namespace ornithopter
"""


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--check", action="store_true", help="print the measurements, do not write the header")
    arguments = parser.parse_args()

    surfaces = {
        "left wing (link_4)": measure_surface(load_stl(MESH_DIR / "link_4.STL"), -1.0, WING_SLICES),
        "right wing (link_6)": measure_surface(load_stl(MESH_DIR / "link_6.STL"), 1.0, WING_SLICES),
        "left tail (link_8)": measure_surface(load_stl(MESH_DIR / "link_8.STL"), -1.0, TAIL_SLICES),
        "right tail (link_10)": measure_surface(load_stl(MESH_DIR / "link_10.STL"), 1.0, TAIL_SLICES),
    }
    for name, surface in surfaces.items():
        outline = sum(row["outline_chord"] for row in surface["rows"]) * surface["span_length"] / len(surface["rows"])
        print(f"{name}: span {surface['span_length']:.4f} m, planform area {surface['projected_area'] * 1e4:.1f} cm^2 "
              f"(outline box {outline * 1e4:.1f} cm^2), height slope {surface['height_slope']:.4f}")

    keel_triangles, keel_parts = fuselage_triangles()
    keel = measure_keel(keel_triangles)
    centre = sum(row["height"] * row["x"] for row in keel["rows"]) / sum(row["height"] for row in keel["rows"])
    print(f"fuselage side view ({', '.join(keel_parts)}): {len(keel['rows'])} slices of {keel['slice_length'] * 1e3:.1f} mm, "
          f"side area {keel['area'] * 1e4:.1f} cm^2, centre of area at x = {centre:.4f} m")

    header = build_header(*surfaces.values(), keel, keel_parts)
    if arguments.check:
        print("check only: header not written")
        return 0
    HEADER_PATH.write_text(header, encoding="utf-8")
    print("written:", HEADER_PATH)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
