#!/usr/bin/env python3
"""v2 against v3 in free flight (stand-alone simulator, full physics).

Designs:
  v2                       airframes/bird2 as released with v2
  A3 / B2 in bird2         bird2's body, mass and drag with the v3 mechanism (hinges at the body sides, centric
                           crank-rocker, gear ratio, torsion-bar springs): the mechanism alone
  bird3 / bird3b           the v3 aircraft: v3 mechanism, frame kit (carbon-rod tail boom with printed connectors,
                           carbon avionics tray), uncovered, 3S battery model on (airframes/bird3, airframes/bird3b)
  bird3 alternatives       (--alternatives) the printed one-piece wireframe with film covering (the kit's
                           predecessor), the FDM shell + keel, and the printed wireframe without covering; these
                           were dropped from the design and are kept for reference only

Every design is trimmed at the design speed (prescribed flapping), then flown 30 s level with the pitch trim
matched to the design speed, a climb at the frequency limit, a full-power climb and a glide with the motor off.

    python tools/compare_v2_v3.py --speed 9.5 --alternatives --camera 9 --write-trims
The level-flight trims of bird3 and bird3b are written back to their airframe files (--write-trims).
"""
from __future__ import annotations

import argparse
import copy
import json
import math
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import make_bird3_airframes as mk  # noqa: E402
from mechanism_study import (Study, apply_trim, climb_rate, history, markdown_table,  # noqa: E402
                             matched_level_flight, write_table)


def mechanism_in_bird2(bird2: dict, key: str) -> dict:
    """bird2's airframe (body, mass, drag) with the v3 mechanism of concept key (A3 or B2)."""
    v3, _ = mk.build(key, bird2, structure="wireframe", frame_path=ROOT / "results/generative/wireframe/wireframe/frame.json")
    airframe = copy.deepcopy(bird2)
    airframe["name"] = f"{key}_in_bird2"
    airframe["drive"] = copy.deepcopy(v3["drive"])
    airframe["drive"].pop("battery", None)
    for link, new in zip(airframe["links"], v3["links"]):
        if link.get("joint") and link["joint"]["name"] in ("joint_4", "joint_6"):
            link["joint"]["xyz"] = new["joint"]["xyz"]
    return airframe


def flight_metrics(row: dict, case: str, result: dict, duration: float) -> list[dict]:
    """Keep the outcome with the numbers. A short or non-finite run isn't a climb/glide measurement."""
    if result["exit"] not in (0, 2):
        raise RuntimeError(f"Simulator failed: {result['out_dir']} (exit {result['exit']})")
    samples = history(result["out_dir"])
    if not samples:
        raise RuntimeError(f"No history: {result['out_dir']}")
    end = samples[-1]["time_s"]
    complete = (result["exit"] == 0 and end >= duration - 0.02 and
                all(math.isfinite(x) for sample in samples for x in sample.values()))
    row[f"{case}_end_s"] = end
    row[f"{case}_min_z_m"] = min(s["z_m"] for s in samples)
    row[f"{case}_peak_roll_deg"] = max(abs(s["roll_right_deg"]) for s in samples)
    row[f"{case}_status"] = "complete" if complete else result.get("crashed", "incomplete")
    return samples if complete else []


def plot_comparison(rows: list[dict], target: float, path: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    titles = ["Level power  /  W", "Motor current  /  A rms", "Peak pushrod load  /  N"]
    fields = ["level_electrical_power_W", "level_motor_current_rms_A", "level_pushrod_force_peak_N"]
    fig, axes = plt.subplots(1, 3, figsize=(13, 2.3 + 0.42 * len(rows)), sharey=True)
    for ax, title, field in zip(axes, titles, fields):
        values = [r.get(field, 0) if r["level_status"] == "complete" else 0 for r in rows]
        colours = ["#00776e" if r.get("battery_x_mm") else "#4e6a93" if "retrimmed" in r["design"] else "#a1adbd"
                   for r in rows]
        bars = ax.barh(range(len(rows)), values, height=0.61, color=colours)
        ax.bar_label(bars, labels=[f"{v:.2f}" if v else "n/a" for v in values], padding=4, fontsize=9)
        ax.set_xlim(0, 1.3 * max(values + [1]))
        ax.set_title(title, loc="left", fontsize=11, pad=12, weight="bold", color="#193954")
        ax.grid(axis="x", alpha=0.22)
        ax.set_axisbelow(True)
        ax.tick_params(axis="both", length=0, labelsize=9)
        for spine in ax.spines.values():
            spine.set_visible(False)
    axes[0].set_yticks(range(len(rows)), labels=[r["design"] for r in rows])
    axes[0].invert_yaxis()
    fig.suptitle(f"Level flight   /   {target:g} m/s target, except original bird2 settings", weight="bold", fontsize=15)
    fig.text(0.01, 0.02, "Full physics  ·  30 s flight, final 10 s measured  ·  Green: frame kit  ·  "
             "See comparison.csv for actual airspeed and manoeuvre status.", fontsize=9, color="#41576f")
    fig.tight_layout(rect=(0, 0.05, 1, 0.97), w_pad=2.4)
    fig.savefig(path, dpi=140)
    plt.close(fig)


def evaluate(study: Study, label: str, airframe: dict, retrim: bool = True) -> tuple[dict, dict]:
    row: dict = {"design": label}
    if retrim:                                   # fly every retrimmed design at the study's design speed
        airframe = copy.deepcopy(airframe)
        airframe["controller"]["pitch"]["speed_reference"] = study.speed
        airframe["launch"]["launch_speed"] = study.speed
    mass = sum(link["mass"] for link in airframe["links"])
    row["mass_g"] = mass * 1000.0
    row["body_drag_area_cm2"] = airframe["body"]["drag_area"][0] * 1e4
    row["trim_speed_mps"] = airframe["controller"]["pitch"]["speed_reference"]
    row.update({k: v for k, v in airframe.get("_layout", {}).items() if k in ("camera_g", "cg_x_mm", "battery_x_mm")})
    trim = study.trim(airframe, row["trim_speed_mps"])
    row.update({"trim_" + k: v for k, v in trim.items() if k != "speed"})
    if retrim:
        if trim.get("trim_result") != "level flight":
            raise RuntimeError(f"No level trim for {label}: {trim}")
        airframe = apply_trim(airframe, trim)
        level, airframe = matched_level_flight(study, airframe, trim, label)
    else:
        # Baseline: v2 controller as released. Do not adjust its pitch to match another speed.
        level = study.fly(airframe, "level0")
    row["setpoint_pitch_deg"] = math.degrees(airframe["controller"]["pitch"]["trim_setpoint"])
    row["setpoint_frequency_hz"] = airframe["controller"]["height"]["trim_frequency"]
    row.update({"level_" + k: v for k, v in level.items() if k != "out_dir"})
    tail = [r for r in flight_metrics(row, "level", level, 30.0) if r["time_s"] >= 20.0]
    if tail:
        pitches = [r["pitch_up_deg"] for r in tail]
        row["level_pitch_swing_deg"] = max(pitches) - min(pitches)
    limit = airframe["drive"]["speed_control"].get("max_frequency", 10.0)
    limited = study.fly(airframe, "climb_limit", duration=14.0, window=4.0, extra=["--frequency", str(limit)])
    limit_rows = flight_metrics(row, "climb_limit", limited, 14.0)
    if limit_rows:
        row["climb_limit_rate_mps"] = climb_rate(limit_rows, 8.0, 14.0)
    row["climb_limit_command_hz"] = limit
    row["climb_limit_frequency_hz"] = limited.get("flap_frequency_hz", "")
    row["climb_limit_power_W"] = limited.get("electrical_power_W", float("nan"))
    climb_air = copy.deepcopy(airframe)
    climb_air["drive"]["speed_control"]["max_frequency"] = 16.0
    climb = study.fly(climb_air, "climb", duration=14.0, window=4.0, extra=["--frequency", "16"])
    climb_rows = flight_metrics(row, "climb", climb, 14.0)
    if climb_rows:
        row["climb_rate_mps"] = climb_rate(climb_rows, 8.0, 14.0)
    row["climb_frequency_hz"] = climb.get("flap_frequency_hz", float("nan"))
    row["climb_power_W"] = climb.get("electrical_power_W", float("nan"))
    row["climb_pushrod_peak_N"] = climb.get("pushrod_force_peak_N", float("nan"))
    glide_air = copy.deepcopy(airframe)
    glide_air["launch"]["start_position"] = [0.0, 0.0, 40.0]
    glide = study.fly(glide_air, "glide", duration=30.0, window=10.0, extra=["--motor-off-time", "12"])
    rows = flight_metrics(row, "glide", glide, 30.0)
    late = [r for r in rows if r["time_s"] >= 18.0]
    if len(late) > 2:
        row["glide_sink_mps"] = -climb_rate(rows, 18.0, late[-1]["time_s"])
        row["glide_airspeed_mps"] = sum(r["airspeed_mps"] for r in late) / len(late)
    row["glide_crashed"] = glide.get("crashed", "")
    problems = [case for case in ("level", "climb_limit", "climb", "glide") if row[f"{case}_status"] != "complete"]
    row["outcome"] = "complete" if not problems else "stopped: " + ", ".join(problems)
    return row, airframe


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--cli", type=Path, default=ROOT / ("build/core/ornithopter_cli.exe" if os.name == "nt" else "build/core/ornithopter_cli"))
    parser.add_argument("--out", type=Path, default=ROOT / "results/v3_comparison")
    parser.add_argument("--work", type=Path, default=ROOT / "build/v3_comparison")
    parser.add_argument("--speed", type=float, default=9.5)
    parser.add_argument("--camera", type=float, default=0.0, metavar="GRAMS",
                        help="also fly bird3 with a camera on the knees (mass only, separate trim)")
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--only", nargs="*", default=None, help="labels to run (default: all)")
    parser.add_argument("--write-trims", action="store_true", help="write the tuned trims into airframes/bird3*")
    parser.add_argument("--alternatives", action="store_true",
                        help="also fly the dropped body alternatives (FDM shell, printed wireframe with / without film)")
    args = parser.parse_args()
    study = Study(args.cli.resolve(), args.work.resolve(), args.out.resolve(), "full", args.speed, args.jobs)
    bird2 = json.loads((ROOT / "airframes/bird2/airframe.json").read_text())
    bird3 = json.loads((ROOT / "airframes/bird3/airframe.json").read_text())
    bird3b = json.loads((ROOT / "airframes/bird3b/airframe.json").read_text())
    v2 = copy.deepcopy(bird2)
    v2["name"] = "v2_bird2"
    v2_retrimmed = copy.deepcopy(bird2)
    v2_retrimmed["name"] = "v2_bird2_retrimmed"
    designs = [
        ("v2 crank-rocker (bird2) as released (10.5 m/s)", v2, False),
        ("v2 crank-rocker (bird2) retrimmed", v2_retrimmed, True),
        ("v3 A3 mechanism in bird2 (equal mass)", mechanism_in_bird2(bird2, "A3"), True),
        ("v3 B2 mechanism in bird2 (equal mass)", mechanism_in_bird2(bird2, "B2"), True),
        ("bird3 (A3, frame kit, uncovered)", bird3, True),
        ("bird3b (B2, frame kit, uncovered)", bird3b, True),
    ]
    if args.camera > 0:
        camera, _ = mk.build("A3", bird2, structure="kit", camera_g=args.camera)
        camera["name"] = "bird3_camera"
        designs.append((f"bird3 + {args.camera:g} g camera (mass only)", camera, True))
    if args.alternatives:
        shell, _ = mk.build("A3", bird2, structure="shell")
        shell["name"] = "bird3_shell"
        bare, _ = mk.build("A3", bird2, structure="wireframe", film_g=0.0,
                           frame_path=ROOT / "results/generative/wireframe/wireframe/frame.json")
        bare["name"] = "bird3_bare_frame"
        film, _ = mk.build("A3", bird2, structure="wireframe", film_g=2.0,
                           frame_path=ROOT / "results/generative/wireframe/wireframe/frame.json")
        film["name"] = "bird3_wireframe_film"
        for alternative in (shell, bare, film):
            alternative["controller"] = copy.deepcopy(bird3["controller"])
            alternative["launch"] = copy.deepcopy(bird3["launch"])
        designs += [("bird3 with the printed wireframe + film", film, True),
                    ("bird3 with FDM shell + keel", shell, True),
                    ("bird3 bare printed wireframe (no covering)", bare, True)]
    if args.only:
        designs = [d for d in designs if any(o in d[0] for o in args.only)]

    if not designs:
        parser.error("no designs selected")

    def run(item):
        label, airframe, retrim = item
        return evaluate(study, label, airframe, retrim)

    results = study.parallel(run, designs)
    rows = [r for r, _ in results]
    write_table(study.out / "comparison.csv", rows)
    plot_comparison(rows, study.speed, study.out / "comparison.png")
    lines = [f"# v2 against v3 in free flight (full physics, design speed {args.speed} m/s)", "",
             "Generated by `tools/compare_v2_v3.py`. Level flight: 30 s, last 10 s measured. All runs use full physics. "
             "Original bird2 keeps the v2 controller settings; use **bird2 retrimmed** for the same-speed comparison. "
             "The two mechanism swaps retain bird2's mass, body and constant supply. The kits model a 3S battery.", "",
             "Climbs: height hold off, 14 s, rate measured from 8 to 14 s. The first uses the normal frequency limit; "
             "the second requests 16 Hz as a stress test, **outside the kit's 10.5 Hz limit**, not a flight recommendation. "
             "Glide: 40 m launch, motor off at 12 s, sink measured from 18 to 30 s. A completed trajectory is not a "
             "structural or stability certification. Incomplete manoeuvres have no rate.", ""]
    lines.append(markdown_table(rows, [
        ("design", "design", ""), ("mass_g", "mass [g]", ".0f"), ("body_drag_area_cm2", "body CdA [cm^2]", ".0f"),
        ("level_flap_frequency_hz", "f [Hz]", ".2f"), ("level_electrical_power_W", "P el [W]", ".2f"),
        ("level_motor_current_rms_A", "I rms [A]", ".2f"), ("level_pushrod_force_peak_N", "pushrod peak [N]", ".0f"),
        ("level_airspeed_mps", "V [m/s]", ".2f"), ("level_pitch_swing_deg", "pitch swing [deg]", ".1f"),
        ("climb_limit_rate_mps", "climb at f limit [m/s]", ".2f"), ("climb_rate_mps", "climb full power [m/s]", ".2f"),
        ("glide_sink_mps", "glide sink [m/s]", ".2f"), ("outcome", "flight runs", "")]))
    kits = [r for r in rows if "battery_x_mm" in r]
    if kits:
        lines += ["", "## Kit settings", "", "Pitch and frequency are the final controller settings, not the fixed-path "
                  "trim estimates. The CSV includes the prescribed trims, peak roll and minimum height of each run.", "",
                  markdown_table(kits, [("design", "design", ""), ("mass_g", "mass [g]", ".1f"),
                                        ("battery_x_mm", "battery x [mm]", ".1f"), ("cg_x_mm", "CG x [mm]", ".2f"),
                                        ("setpoint_pitch_deg", "pitch [deg]", ".3f"),
                                        ("trim_elevator_deg", "elevator [deg]", ".2f"),
                                        ("setpoint_frequency_hz", "flap bias [Hz]", ".3f")])]
        if args.camera > 0:
            lines += ["", "The camera case uses the available strap travel and adds inertia and weight, not camera drag or "
                      "electrical load. It does not change the standard airframes."]
        reference = next((r for r in rows if "retrimmed" in r["design"]), None)
        standard = next((r for r in kits if r["design"].startswith("bird3 (")), None)
        if reference and standard and all(r["level_status"] == "complete" for r in (reference, standard)):
            power_change = 100 * (standard["level_electrical_power_W"] / reference["level_electrical_power_W"] - 1)
            lines += ["", f"**bird3 vs retrimmed bird2:** {power_change:+.1f}% level electrical power at the "
                      f"{study.speed:g} m/s target. These are motor-drive estimates, not total avionics consumption."]
    lines += ["", "![Level flight comparison](comparison.png)"]
    (study.out / "summary.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    if args.write_trims:
        for (label, airframe, _), (metrics, tuned) in zip(designs, results):
            for name in ("bird3", "bird3b"):
                if airframe.get("name") == name:
                    if (metrics["level_status"] != "complete" or
                            abs(metrics["level_airspeed_mps"] - study.speed) > 0.1 or
                            abs(metrics["level_height_error_m"]) > 0.1):
                        raise RuntimeError(f"Refusing to install an unsettled trim for {name}")
                    path = ROOT / "airframes" / name / "airframe.json"
                    current = json.loads(path.read_text())
                    current["controller"] = tuned["controller"]
                    current["launch"] = tuned["launch"]
                    path.write_text(json.dumps(current, indent=1) + "\n")
                    print(f"trims written to {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
