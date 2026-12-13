#!/usr/bin/env python3
"""Wing study on bird3: wing section, passive feathering and a two-panel (jointed) wing.

Variants of airframes/bird3/airframe.json (full physics, design speed 10.5 m/s); each is trimmed (prescribed
flapping) and flown 30 s with all controllers at the matched speed (tools/mechanism_study.py helpers):

  sections   flat membrane (bird2/bird3 baseline), 4 % cambered plate, thin cambered low-Re airfoil
             (~6 % thick, rounded nose: leading-edge suction recovered), compliant membrane (cambers under load)
  feathering passive nose-down twist on the downstroke / nose-up on the upstroke, from the hinge rate:
             none (rigid), linear along the span (rate_gain 0.032 / 0.06), uniform from the root
             (span_exponent 0: the whole wing pitches about its spar - a passive root-feathering hinge)
  jointed    outer panel (from 55 % span) on a passive chordwise hinge with a torsion spring (k = 0.3, 0.8,
             2 N m/rad, light damping): the hand wing lags the arm wing like a bird's or a multi-link wing
             one-way: the same hinge with a stop that holds the hand straight under the downstroke load and
             a preloaded spring; on the upstroke the hand folds down (relieving its negative lift) and the
             spring brings it back against the stop

Numerics: a lightly damped passive hand hinge couples with the unsteady (added-mass) aerodynamics, which are
explicit in time; at the default 1 ms step that loop goes unstable (the flight diverges within ~2 s, while a
rigid split wing flies).  The jointed variants are therefore flown at 0.5 ms (converged: 0.25 ms gives the
same result, see the reference rows).  The trim (prescribed flapping) holds passive joints at their spring
reference, so the jointed rows' trim columns are those of the rigid split wing; their flight columns include
the hinge.

    python tools/wing_study.py --out results/wing_study
"""
from __future__ import annotations

import argparse
import csv
import copy
import json
import math
import os
import re
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT))
from mechanism_study import Study, apply_trim, markdown_table, matched_level_flight, write_table  # noqa: E402
from tools.ornithopter_import.sdf_writer import rest_poses  # noqa: E402

SECTIONS = {
    "flat membrane (baseline)": {},
    "cambered plate 4 %": {"alpha_zero_lift": -0.08, "cd0": 0.022, "alpha_stall": math.radians(12.0),
                           "suction_efficiency": 0.6},
    "thin low-Re airfoil (6 % thick, 3 % camber)": {"alpha_zero_lift": -0.06, "cd0": 0.016, "lift_slope_2d": 0.92 * 2 * math.pi,
                                                    "alpha_stall": math.radians(11.0), "suction_efficiency": 0.85},
}


def wing_surfaces(airframe):
    return [s for s in airframe["surfaces"] if s["role"] == "wing"]


def _number(value: str):
    """CSV cell -> float when it is a number (so the merged table formats like fresh rows)."""
    try:
        return float(value)
    except (TypeError, ValueError):
        return value


def variant_section(base, name, changes, membrane=False):
    af = copy.deepcopy(base)
    af["name"] = "ws_" + re.sub(r"[^A-Za-z0-9]+", "_", name).strip("_")
    for s in wing_surfaces(af):
        s["section"].update(changes)
        if membrane:
            s.setdefault("membrane", {})["enabled"] = True
    return af


def variant_twist(base, name, rate_gain, span_exponent):
    af = copy.deepcopy(base)
    af["name"] = "ws_" + re.sub(r"[^A-Za-z0-9]+", "_", name).strip("_")
    for s in wing_surfaces(af):
        s["twist"]["rate_gain"] = rate_gain
        s["twist"]["span_exponent"] = span_exponent
    return af


def split_stations(stations, eta):
    """Inner and outer station lists (span fractions rescaled to 0..1) of a planform cut at eta."""
    rows = np.array(stations, float)

    def at(x):
        return [float(np.interp(x, rows[:, 0], rows[:, k])) for k in (1, 2)]

    inner = [[r[0] / eta, r[1], r[2]] for r in stations if r[0] < eta] + [[1.0] + at(eta)]
    outer = [[0.0] + at(eta)] + [[(r[0] - eta) / (1 - eta), r[1], r[2]] for r in stations if r[0] > eta]
    return inner, outer


def variant_jointed(base, name, stiffness, eta=0.55, damping=0.004, hinge_mass=0.0015, hand_centroid=0.4,
                    one_way=False, preload=0.15):
    """Split each wing at eta of the span into an arm panel and a hand panel on a passive sprung hinge.

    Mass: the hand panel takes the area fraction of the wing mass with its centre at hand_centroid of the
    hand span; the arm panel keeps the rest with its centre placed so that the wing's first moment about
    the root is unchanged.  hinge_mass (hinge, torsion spring, fittings) is added at the cut.  Passive
    feathering: the hand panel feathers uniformly with the mean of the baseline linear law over the hand.
    one_way: a stop at the straight position blocks the hand from bending up (downstroke load); the spring
    is preloaded against the stop by `preload` rad; the hand folds down up to 0.8 rad.
    """
    af = copy.deepcopy(base)
    af["name"] = "ws_" + re.sub(r"[^A-Za-z0-9]+", "_", name).strip("_")
    links = {l["name"]: l for l in af["links"]}
    poses = rest_poses(base)
    new_links, new_surfaces = [], []
    for s in wing_surfaces(af):
        link = links[s["link"]]
        pf = s["planform"]
        rows = np.array(pf["stations"], float)
        fine = np.linspace(0.0, 1.0, 401)
        chord = np.interp(fine, rows[:, 0], rows[:, 1])
        inner_mask = fine <= eta
        area_inner = float(np.sum(0.5 * (chord[inner_mask][1:] + chord[inner_mask][:-1]) * np.diff(fine[inner_mask])))
        area_total = float(np.sum(0.5 * (chord[1:] + chord[:-1]) * np.diff(fine)))
        fraction_outer = 1.0 - area_inner / max(area_total, 1e-9)
        span_axis = np.array(pf["span_axis"])
        root = np.array(pf["root"])
        length = pf["span_length"]
        cut = root + span_axis * eta * length
        inner, outer = split_stations(pf["stations"], eta)
        outer_name = s["link"] + "_outer"
        mass_total = link["mass"]
        mass_outer = mass_total * fraction_outer
        mass_inner = mass_total - mass_outer
        com = np.array(link["com"])
        r_total = float(np.dot(com - root, span_axis))
        off_span = com - span_axis * r_total          # the centre's chordwise / thickness offset, at the root
        r_outer = (eta + hand_centroid * (1.0 - eta)) * length
        r_inner = (mass_total * r_total - mass_outer * r_outer) / mass_inner
        com_outer_parent = off_span + span_axis * r_outer
        com_inner = off_span + span_axis * r_inner
        # hinge hardware at the cut, on the arm panel
        com_inner = (com_inner * mass_inner + cut * hinge_mass) / (mass_inner + hinge_mass)
        # which sign of the hinge angle moves the hand tip up (body z)
        rotation = poses[s["link"]][:3, :3]
        tip_velocity = np.cross(rotation @ np.array(pf["chord_axis"]), rotation @ (span_axis * (1.0 - eta) * length))
        up = 1.0 if tip_velocity[2] > 0.0 else -1.0
        lower, upper, reference = -0.8, 0.8, 0.0
        if one_way:
            lower, upper = (-0.8, 0.0) if up > 0 else (0.0, 0.8)
            reference = up * preload
        new_links.append({
            "name": outer_name, "parent": s["link"],
            "joint": {"name": s["link"] + "_hand_joint", "type": "revolute", "xyz": [round(float(v), 6) for v in cut],
                      "rpy": [0.0, 0.0, 0.0], "axis": [round(float(v), 6) for v in pf["chord_axis"]],
                      "lower": lower, "upper": upper, "effort": 2.0, "velocity": 80.0, "damping": damping,
                      "spring_stiffness": stiffness, "spring_reference": reference},
            "mass": round(mass_outer, 6), "com": [round(float(v), 6) for v in (com_outer_parent - cut)],
            "inertia": {k: v * fraction_outer ** 2 for k, v in link["inertia"].items()},
        })
        link["mass"] = round(mass_inner + hinge_mass, 6)
        link["com"] = [round(float(v), 6) for v in com_inner]
        link["inertia"] = {k: v * (1 - fraction_outer) ** 2 for k, v in link["inertia"].items()}
        pf_inner = dict(pf, span_length=round(length * eta, 6), stations=inner)
        pf_outer = dict(pf, root=[0.0, 0.0, 0.0], span_length=round(length * (1 - eta), 6), stations=outer)
        s["planform"] = pf_inner
        outer_surface = copy.deepcopy(s)
        outer_surface["name"] = s["name"] + "_hand"
        outer_surface["link"] = outer_name
        outer_surface["planform"] = pf_outer
        outer_surface.pop("partner", None)
        twist = s["twist"]
        if twist.get("span_exponent", 1.0) > 0.0:
            # arm panel: the baseline law over its own span fraction reaches eta^n of the tip value at the
            # cut, so scale it; hand panel: uniform, the mean of the baseline law over the hand
            n = twist.get("span_exponent", 1.0)
            twist["rate_gain"] = twist["rate_gain"] * eta ** n
            mean_hand = (1.0 - eta ** (n + 1.0)) / ((n + 1.0) * (1.0 - eta))
            outer_surface["twist"]["rate_gain"] = round(outer_surface["twist"]["rate_gain"] * mean_hand, 6)
            outer_surface["twist"]["span_exponent"] = 0.0
        new_surfaces.append(outer_surface)
    # partners of the hand panels
    hands = {s["side"]: s for s in new_surfaces}
    if "left" in hands and "right" in hands:
        hands["left"]["partner"], hands["right"]["partner"] = hands["right"]["name"], hands["left"]["name"]
    af["links"] += new_links
    af["surfaces"] += new_surfaces
    for s in wing_surfaces(af):
        s["strips"] = 8
    return af


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--base", type=Path, default=ROOT / "airframes/bird3/airframe.json")
    parser.add_argument("--out", type=Path, default=ROOT / "results/wing_study")
    parser.add_argument("--work", type=Path, default=ROOT / "build/wing_study")
    parser.add_argument("--speed", type=float, default=10.5)
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--only", help="regular expression: run only the matching variants and merge them into "
                                       "the existing wing_study.csv")
    parser.add_argument("--plot-only", action="store_true", help="redraw wing_study.png from wing_study.csv")
    parser.add_argument("--cli", type=Path, default=ROOT / ("build/core/ornithopter_cli.exe" if os.name == "nt" else "build/core/ornithopter_cli"))
    args = parser.parse_args()
    if args.plot_only:
        with (args.out / "wing_study.csv").open() as handle:
            rows = [{k: _number(v) for k, v in row.items() if v != ""} for row in csv.DictReader(handle)]
        plot_summary(rows, args.out / "wing_study.png")
        return 0
    base = json.loads(args.base.read_text())
    study = Study(args.cli.resolve(), args.work.resolve(), args.out.resolve(), "full", args.speed, args.jobs)
    fine_step = ["--dt", "0.0005"]
    variants = []
    for name, changes in SECTIONS.items():
        variants.append(("section", name, variant_section(base, name, changes), {}))
    variants.append(("section", "compliant membrane", variant_section(base, "compliant membrane", {}, membrane=True), {}))
    for name, gain, exponent in (("rigid (no feathering)", 0.0, 1.0), ("linear feathering 0.032 (baseline)", 0.032, 1.0),
                                 ("linear feathering 0.045", 0.045, 1.0), ("linear feathering 0.06", 0.06, 1.0),
                                 ("root feathering 0.02 (uniform)", 0.02, 0.0), ("root feathering 0.04 (uniform)", 0.04, 0.0)):
        variants.append(("feathering", name, variant_twist(base, name, gain, exponent), {}))
    # reference rows for the jointed group: the baseline wing at the same 0.5 ms step, and a step check
    reference = variant_section(base, "baseline at 0.5 ms", {})
    variants.append(("jointed", "one-piece wing (baseline) at 0.5 ms", reference, {"fly_extra": fine_step}))
    for k in (0.3, 0.8, 2.0):
        variants.append(("jointed", f"two-panel wing, hand hinge {k} N m/rad", variant_jointed(base, f"jointed {k}", k),
                         {"fly_extra": fine_step}))
    variants.append(("jointed", "two-panel wing, hand hinge 0.8 N m/rad, 0.25 ms step (convergence check)",
                     variant_jointed(base, "jointed 0.8 fine", 0.8), {"fly_extra": ["--dt", "0.00025"]}))
    for k in (0.3, 0.8):
        variants.append(("jointed", f"two-panel wing, one-way hand hinge {k} N m/rad (stop on the downstroke, "
                                    f"folds on the upstroke)",
                         variant_jointed(base, f"jointed one way {k}", k, one_way=True), {"fly_extra": fine_step}))
    order = [v[1] for v in variants]
    previous = []
    if args.only:
        pattern = re.compile(args.only)
        variants = [v for v in variants if pattern.search(v[1])]
        csv_path = study.out / "wing_study.csv"
        if csv_path.exists():
            with csv_path.open() as handle:
                previous = [{k: _number(v) for k, v in row.items() if v != ""} for row in csv.DictReader(handle)]
        print("running:", [v[1] for v in variants])

    def evaluate(item):
        group, name, airframe, options = item
        row = {"group": group, "variant": name}
        trim = study.trim(airframe)
        for guess in (6.0, 7.0, 8.5, 4.0):
            if "pitch_deg" in trim:
                break
            # the solver starts from 0.82 x the airframe's trim frequency; heavier feathering needs more
            trim = study.trim(airframe, extra=["--frequency-guess", str(guess)])
            if "pitch_deg" in trim:
                row["trim_note"] = f"frequency guess {guess} Hz"
        row.update({"trim_" + k: v for k, v in trim.items() if k != "speed"})
        if "pitch_deg" in trim:
            airframe = apply_trim(airframe, trim)
        level, airframe = matched_level_flight(study, airframe, trim, name, iterations=1,
                                               fly_extra=options.get("fly_extra"))
        row.update({"level_" + k: v for k, v in level.items() if k != "out_dir"})
        return row

    rows = study.parallel(evaluate, variants)
    if args.only:
        fresh = {r["variant"]: r for r in rows}
        merged = {r["variant"]: r for r in previous if r.get("variant") in order}
        merged.update(fresh)
        rows = [merged[name] for name in order if name in merged]
    write_table(study.out / "wing_study.csv", rows)
    lines = ["# Wing study on bird3 (full physics, 10.5 m/s)", "",
             "Generated by `tools/wing_study.py`.  Trim: prescribed flapping, level flight (aerodynamic power); flight: 30 s "
             "free flight with all controllers at the matched speed (electrical power, last 10 s).  Jointed rows fly at "
             "0.5 ms (the passive hand hinge needs it, see the script's docstring); their trim columns are those of the "
             "rigid split wing (the trim holds passive joints).", ""]
    lines.append(markdown_table(rows, [("group", "group", ""), ("variant", "variant", ""), ("trim_frequency", "trim f [Hz]", ".2f"),
                                       ("trim_pitch_deg", "trim pitch [deg]", ".2f"), ("trim_aero_power_W", "aero power [W]", ".2f"),
                                       ("level_flap_frequency_hz", "flight f [Hz]", ".2f"),
                                       ("level_electrical_power_W", "P el [W]", ".2f"), ("level_airspeed_mps", "V [m/s]", ".2f"),
                                       ("level_pushrod_force_peak_N", "pushrod peak [N]", ".0f"), ("trim_trim_result", "trim", ""),
                                       ("level_crashed", "flight", "")]))
    (study.out / "summary.md").write_text("\n".join(lines) + "\n")
    plot_summary(rows, study.out / "wing_study.png")
    print("\n".join(lines))
    return 0


def plot_summary(rows: list[dict], path: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import textwrap
    if not rows:
        return
    colours = {"section": "#4c72b0", "feathering": "#dd8452", "jointed": "#55a868"}
    fig, ax = plt.subplots(figsize=(12.5, 0.5 * len(rows) + 1.4))
    labels = ["\n".join(textwrap.wrap(f"{r['group']}: {r['variant']}", 58)) for r in rows]
    flown = [isinstance(r.get("level_electrical_power_W"), float) and not r.get("level_crashed") for r in rows]
    power = [r["level_electrical_power_W"] if ok else 0.0 for r, ok in zip(rows, flown)]
    ax.barh(range(len(rows)), power, color=[colours.get(r["group"], "grey") for r in rows])
    for i, r in enumerate(rows):
        if flown[i]:
            peak = r.get("level_pushrod_force_peak_N")
            note = f"{power[i]:.1f} W" + (f", pushrod peak {peak:.0f} N" if isinstance(peak, float) else "")
        else:
            note = "no level flight (cannot make enough thrust: over-feathered)"
        ax.text(power[i] + 0.3, i, note, va="center", fontsize=8)
    ax.set_yticks(range(len(rows)))
    ax.set_yticklabels(labels, fontsize=8)
    ax.invert_yaxis()
    ax.set_xlabel("electrical power in 30 s level flight at 10.5 m/s [W] (lower is better)")
    ax.set_xlim(0, max(power) * 1.45)
    ax.set_title("bird3 wing study (full physics)")
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    raise SystemExit(main())
