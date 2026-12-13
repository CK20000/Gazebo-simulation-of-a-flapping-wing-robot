#!/usr/bin/env python3
"""Loads, load rates ("jerk") and strength of the crank-rocker parts of a flapping drive.

The crank-rocker is the part of an ornithopter that breaks: the pushrods and rocker hinges see a
load that reverses twice per wingbeat, the stroke reversals give large force rates, and every
wingbeat is one fatigue cycle (10 Hz for 10 minutes = 6000 cycles per flight).  This tool

1. flies the airframe in the simulator (``ornithopter_cli fly --linkage-log``) for a set of load
   cases (cruise with height hold, full-power climb, pull-up),
2. reads the per-step linkage history: signed pushrod force (+ = compression), hinge torques,
   spring torques, wing angles, crank torque,
3. derives per wing: peak compression / tension, mean and alternating parts, number of force
   reversals per wingbeat (each reversal crosses the play of the joints: an impact if there is
   play), the largest force rate dF/dt, wing angular acceleration and jerk,
4. checks every part listed in a design file (crank pin, crank arm, pushrod buckling, rod ends,
   rocker horn, horn-to-tube joint, wing tube, hinge bushings, torsion bars) for static strength
   and for fatigue (Goodman, alternating + mean stress of every wingbeat), and
5. writes a markdown report, a JSON summary and plots.

Run (from the repository root):

    python tools/linkage_loads.py tools/linkage_designs/bird3b_iter1.json --out results/linkage/bird3b_iter1

The design file names the airframe and the parts; see tools/linkage_designs/*.json.  Material
values are typical handbook values (listed in MATERIALS) and are assumptions, not test data.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
CLI = ROOT / "build" / "core" / ("ornithopter_cli.exe" if os.name == "nt" else "ornithopter_cli")

# Typical values [MPa]; fatigue limits for ~1e7 cycles with surface/size factors (assumptions).
MATERIALS = {
    "steel_hardened": {"Su": 1000.0, "Sy": 850.0, "Se": 380.0, "shear_factor": 0.577, "note": "hardened steel pin / ball stud"},
    "steel_8_8": {"Su": 800.0, "Sy": 640.0, "Se": 250.0, "shear_factor": 0.577, "note": "M3 bolt, property class 8.8"},
    "bearing": {"Su": 1.0, "Sy": 1.0, "Se": 1.0, "note": "catalogue ratings used instead (NSK)"},
    "steel_stainless_ball": {"Su": 700.0, "Sy": 450.0, "Se": 250.0, "shear_factor": 0.577, "note": "stainless ball stud"},
    "al7075": {"Su": 572.0, "Sy": 503.0, "Se": 110.0, "shear_factor": 0.577, "note": "7075-T6 (notched, 1e7)"},
    "ti64": {"Su": 950.0, "Sy": 880.0, "Se": 480.0, "shear_factor": 0.577, "note": "Ti-6Al-4V bar, polished"},
    "cfrp_ud": {"Su": 1500.0, "Sy": 1500.0, "Se": 700.0, "Sc": 900.0, "note": "pultruded carbon rod (0 deg)"},
    "cfrp_tube_shear": {"Su": 60.0, "Sy": 60.0, "Se": 30.0, "note": "roll-wrapped carbon tube, in-plane shear"},
    "cfrp_plate": {"Su": 450.0, "Sy": 450.0, "Se": 200.0, "note": "quasi-isotropic carbon plate"},
    "pa66gf30": {"Su": 150.0, "Sy": 150.0, "Se": 35.0, "note": "PA66-GF30, conditioned"},
    "pom": {"Su": 65.0, "Sy": 65.0, "Se": 25.0, "note": "POM ball-link socket"},
    "epoxy_bond": {"Su": 20.0, "Sy": 20.0, "Se": 6.0, "note": "toughened epoxy lap shear"},
}

LOAD_CASES = {
    "cruise": {"args": ["--duration", "30"], "log_from": 25.0, "label": "cruise (height hold, settled: 25-30 s)"},
    "climb_full": {"args": ["--duration", "12", "--frequency", "{max_frequency}"], "log_from": 8.0,
                   "label": "climb at the speed controller's frequency limit"},
    "pull_up": {"args": ["--duration", "14", "--pitch-stick", "1", "--pitch-from", "10", "--pitch-to", "11.5"],
                "log_from": 9.5, "label": "pull-up (full pitch stick 1.5 s)"},
}


def run_case(airframe: Path, case: str, out_dir: Path, max_frequency: float, cli: Path = CLI) -> Path:
    spec = LOAD_CASES[case]
    out_dir.mkdir(parents=True, exist_ok=True)
    args = [a.format(max_frequency=max_frequency) for a in spec["args"]]
    command = [str(cli), "fly", "--airframe", str(airframe), "--out-dir", str(out_dir),
               "--linkage-log", str(spec["log_from"])] + args
    result = subprocess.run(command, capture_output=True, text=True, cwd=ROOT)
    if result.returncode != 0:
        raise RuntimeError(f"{case}: simulator failed\n{result.stdout}\n{result.stderr}")
    (out_dir / "cli_output.txt").write_text(result.stdout + result.stderr)
    return out_dir / "flight_linkage.csv"


def read_history(path: Path) -> dict:
    with path.open() as handle:
        rows = list(csv.reader(handle))
    header = rows[0]
    data = np.array([[float(v) for v in row] for row in rows[1:] if row], dtype=float)
    return {name: data[:, k] for k, name in enumerate(header)}


def smooth(values: np.ndarray, width: int = 3) -> np.ndarray:
    if width <= 1:
        return values
    kernel = np.ones(width) / width
    return np.convolve(values, kernel, mode="same")


def wingbeat_slices(crank_deg: np.ndarray) -> list[slice]:
    """Index ranges of complete crank revolutions."""
    wraps = np.where(np.diff(crank_deg) < -180.0)[0] + 1
    return [slice(wraps[k], wraps[k + 1]) for k in range(len(wraps) - 1)]


def harmonic_derivatives(t: np.ndarray, y: np.ndarray, beats: list[slice], harmonics: int = 8) -> tuple[np.ndarray, ...]:
    """Rate, acceleration and jerk of y from a Fourier fit over every complete wingbeat (fundamental = that beat's
    frequency, up to `harmonics` harmonics).  Finite differences of the simulated angle amplify the 1 ms step noise
    and the linkage-compliance ripple by (2 pi f)^3; the fit keeps what the mechanism and the aerodynamics really
    impose (8 harmonics reach ~60-90 Hz)."""
    rate = np.full_like(y, np.nan)
    acceleration = np.full_like(y, np.nan)
    jerk = np.full_like(y, np.nan)
    for beat in beats:
        tb = t[beat]
        if len(tb) < 4 * harmonics + 2:
            continue
        period = tb[-1] - tb[0] + (tb[1] - tb[0])
        w = 2.0 * math.pi / period
        tau = tb - tb[0]
        columns = [np.ones_like(tau)]
        for k in range(1, harmonics + 1):
            columns += [np.cos(k * w * tau), np.sin(k * w * tau)]
        coef, *_ = np.linalg.lstsq(np.column_stack(columns), y[beat], rcond=None)
        r = np.zeros_like(tau)
        a = np.zeros_like(tau)
        j = np.zeros_like(tau)
        for k in range(1, harmonics + 1):
            c, s = coef[2 * k - 1], coef[2 * k]
            kw = k * w
            cos_t, sin_t = np.cos(kw * tau), np.sin(kw * tau)
            r += kw * (-c * sin_t + s * cos_t)
            a += kw ** 2 * (-c * cos_t - s * sin_t)
            j += kw ** 3 * (c * sin_t - s * cos_t)
        rate[beat], acceleration[beat], jerk[beat] = r, a, j
    return rate, acceleration, jerk


def wing_statistics(history: dict, wing: int) -> dict:
    t = history["time_s"]
    dt = float(np.median(np.diff(t)))
    force = history[f"w{wing}_pushrod_force_N"]
    angle = np.radians(history[f"w{wing}_angle_deg"])
    pushrod_torque = history[f"w{wing}_pushrod_torque_Nm"]
    spring = history[f"w{wing}_spring_torque_Nm"]
    beats = wingbeat_slices(history["crank_deg"])
    reversals = []
    for beat in beats:
        signs = np.sign(force[beat])
        signs = signs[signs != 0]
        reversals.append(int(np.count_nonzero(np.diff(signs))))
    force_rate, _, _ = harmonic_derivatives(t, force, beats, harmonics=12)
    rate, acceleration, jerk = harmonic_derivatives(t, angle, beats, harmonics=8)
    force_rate = np.nan_to_num(force_rate)
    rate, acceleration, jerk = (np.nan_to_num(v) for v in (rate, acceleration, jerk))
    frequency = len(beats) / max(t[beats[-1]][-1] - t[beats[0]][0], 1e-9) if beats else 0.0
    cubic_mean_force = float(np.mean(np.abs(force) ** 3) ** (1.0 / 3.0))
    rms_force = float(np.sqrt(np.mean(force ** 2)))
    return {
        "wingbeats": len(beats),
        "compression_peak_N": float(max(force.max(), 0.0)),
        "tension_peak_N": float(max(-force.min(), 0.0)),
        "abs_peak_N": float(np.abs(force).max()),
        "mean_N": float(force.mean()),
        "alternating_N": float(0.5 * (force.max() - force.min())),
        "reversals_per_wingbeat": float(np.mean(reversals)) if reversals else 0.0,
        "force_rate_peak_N_per_ms": float(np.abs(force_rate).max() / 1000.0),
        "pushrod_torque_peak_Nm": float(np.abs(pushrod_torque).max()),
        "spring_torque_peak_Nm": float(np.abs(spring).max()),
        "wing_rate_peak_rad_s": float(np.abs(rate).max()),
        "wing_acceleration_peak_rad_s2": float(np.abs(acceleration).max()),
        "wing_jerk_peak_rad_s3": float(np.abs(jerk).max()),
        "flap_frequency_hz": float(frequency),
        "cubic_mean_force_N": cubic_mean_force,
        "rms_force_N": rms_force,
        "per_beat_force_extremes": [(float(force[b].min()), float(force[b].max())) for b in beats],
        "per_beat_pushrod_torque_extremes": [(float(pushrod_torque[b].min()), float(pushrod_torque[b].max())) for b in beats],
        "per_beat_spring_extremes": [(float(spring[b].min()), float(spring[b].max())) for b in beats],
    }


# --------------------------------------------------------------------------------------- part checks
def stress_per_load(part: dict) -> tuple[float, str]:
    """Stress [MPa] per unit load (N or N m) and the kind of stress, for the part's idealisation."""
    kind = part["type"]
    if kind == "cantilever_pin":       # pin loaded at `arm_mm` from its support, bending at the root
        d = part["d_mm"]
        return 32.0 * part["arm_mm"] / (math.pi * d ** 3), "bending"
    if kind == "double_shear_pin":     # pin in a clevis: shear on two sections + bending of a short beam
        d = part["d_mm"]
        shear = 2.0 / (math.pi * d ** 2)            # F / (2 A)
        bending = 32.0 * (part["gap_mm"] / 4.0) / (math.pi * d ** 3)   # simply supported, central load
        return max(shear / 0.577, bending), "bending/shear"
    if kind == "beam_rect":            # rectangular section bent by load * moment_arm (or by a torque)
        z = part["t_mm"] * part["w_mm"] ** 2 / 6.0
        arm = part.get("moment_arm_mm", 1000.0)       # torques are given in N m -> N mm
        return arm / z, "bending"
    if kind == "column":               # axial stress; buckling handled separately
        if "w_mm" in part:
            area = part["w_mm"] * part["t_mm"]
        else:
            area = math.pi * part["d_mm"] ** 2 / 4.0
        return 1.0 / area, "axial"
    if kind == "tube_torsion":
        do, di = part["do_mm"], part["di_mm"]
        j = math.pi * (do ** 4 - di ** 4) / 32.0
        return 1000.0 * (do / 2.0) / j, "shear"
    if kind == "shaft_torsion":
        d = part["d_mm"]
        return 1000.0 * 16.0 / (math.pi * d ** 3), "shear"
    if kind == "bond":                 # torque through a bonded sleeve: tau = T / (2 pi r^2 L)
        r = part["d_mm"] / 2.0
        return 1000.0 / (2.0 * math.pi * r * r * part["length_mm"]), "shear"
    if kind == "bushing":              # bearing pressure F / (d L count)
        return 1.0 / (part["d_mm"] * part["length_mm"] * part.get("count", 1)), "pressure"
    if kind == "round_bending":        # solid or tubular round section, outer fibre stress
        d = part["d_mm"]
        bore = part.get("di_mm", 0.0)
        if not 0 <= bore < d:
            raise ValueError(f"Invalid section dimensions: {part['name']}")
        arm = part.get("arm_mm", 1000.0)
        return 32.0 * arm * d / (math.pi * (d ** 4 - bore ** 4)), "bending"
    if kind in ("rated", "ball_bearing"):   # catalogue part with a rated load
        return 1.0, "load"
    raise ValueError(f"unknown part type {kind}")


def load_series(stats: dict, part: dict) -> list[tuple[float, float]]:
    factor = part.get("load_factor", 1.0)
    return [(lo * factor, hi * factor) for lo, hi in _load_series(stats, part)]


def _load_series(stats: dict, part: dict) -> list[tuple[float, float]]:
    load = part["load"]
    if load == "pushrod":
        extremes = stats["per_beat_force_extremes"]
        if part["type"] in ("cantilever_pin", "double_shear_pin", "beam_rect", "bushing", "rated", "ball_bearing",
                            "round_bending"):
            # these parts see the magnitude of the load, with the direction reversing: fully reversed
            return [(min(lo, -hi) if lo < 0 < hi else -max(abs(lo), abs(hi)), max(abs(lo), abs(hi))) for lo, hi in extremes] \
                if part.get("reversing", True) else [(min(abs(lo), abs(hi)), max(abs(lo), abs(hi))) for lo, hi in extremes]
        return extremes
    if load == "pushrod_torque":
        return stats["per_beat_pushrod_torque_extremes"]
    if load == "spring_torque":
        return stats["per_beat_spring_extremes"]
    raise ValueError(f"unknown load {load}")


def check_part(part: dict, stats: dict) -> dict:
    per_load, kind = stress_per_load(part)
    series = load_series(stats, part)
    material = MATERIALS[part["material"]]
    shear = kind == "shear" and "shear_factor" in material
    su = material["Su"] * (material["shear_factor"] if shear else 1.0)
    se = material["Se"] * (material["shear_factor"] if shear else 1.0)
    worst_static = 0.0
    worst_fatigue = 0.0
    for lo, hi in series:
        s_lo, s_hi = lo * per_load, hi * per_load
        peak = max(abs(s_lo), abs(s_hi))
        worst_static = max(worst_static, peak)
        amplitude = 0.5 * abs(s_hi - s_lo)
        mean = 0.5 * (s_hi + s_lo)
        mean_effect = abs(mean) if (kind in ("shear", "pressure", "load") or mean > 0 or part["type"] == "column") else 0.0
        usage = amplitude / se + mean_effect / su
        worst_fatigue = max(worst_fatigue, usage)
    result = {
        "part": part["name"],
        "idealisation": part["type"],
        "material": part["material"],
        "peak_stress_MPa": round(worst_static, 1),
        "static_factor": round(su / worst_static, 2) if worst_static > 0 else None,
        "fatigue_factor": round(1.0 / worst_fatigue, 2) if worst_fatigue > 0 else None,
    }
    if part["type"] == "column":
        e = part["E_GPa"] * 1000.0
        if "w_mm" in part:
            inertia = part.get("I_mm4", part["w_mm"] * part["t_mm"] ** 3 / 12.0)
        else:
            inertia = part.get("I_mm4", math.pi * part["d_mm"] ** 4 / 64.0)
        k = part.get("effective_length_factor", 1.0)
        critical = math.pi ** 2 * e * inertia / (k * part["length_mm"]) ** 2
        compression = max(max(hi, 0.0) for lo, hi in series)
        result["buckling_load_N"] = round(critical, 1)
        result["buckling_factor"] = round(critical / compression, 2) if compression > 0 else None
    if part["type"] == "bushing":
        r_m = part["d_mm"] / 2000.0
        if part.get("relative_motion") == "rotation":     # eye on a crank pin: one full turn per wingbeat
            velocity = 2.0 * math.pi * r_m * stats.get("flap_frequency_hz", 0.0)
        else:                                            # oscillating hinge: mean sliding speed
            velocity = stats["wing_rate_peak_rad_s"] * r_m * 2.0 / math.pi
        pressure = max(max(abs(lo), abs(hi)) for lo, hi in series) * per_load
        mean_pressure = stats.get("rms_force_N", 0.0) * part.get("load_factor", 1.0) * per_load
        result["pv_MPa_m_s"] = round(mean_pressure * velocity, 3)     # PV from the rms load (wear, heating)
        result["pv_limit"] = part.get("pv_limit")
        result["pv_factor"] = round(part["pv_limit"] / (mean_pressure * velocity), 2) if part.get("pv_limit") else None
        result["static_factor"] = round(part.get("pressure_limit_MPa", 35.0) / pressure, 2)
        result["fatigue_factor"] = None
    if part["type"] == "ball_bearing":
        peak = max(max(abs(lo), abs(hi)) for lo, hi in series)
        load = stats["cubic_mean_force_N"] * part.get("load_factor", 1.0)
        revolutions = (part["C_N"] / max(load, 1e-9)) ** 3 * 1e6
        hours = revolutions / (3600.0 * max(stats.get("flap_frequency_hz", 1.0), 1e-6))
        result["peak_stress_MPa"] = None
        result["peak_load_N"] = round(peak, 1)
        result["static_factor"] = round(part["C0_N"] / peak, 2)
        result["fatigue_factor"] = None
        result["L10_hours"] = round(hours, 0)
    if part["type"] == "rated":
        peak = max(max(abs(lo), abs(hi)) for lo, hi in series)
        result["peak_stress_MPa"] = None
        result["peak_load_N"] = round(peak, 1)
        result["static_factor"] = round(part["rated_N"] / peak, 2)
        result["fatigue_factor"] = round(part.get("fatigue_rated_N", 0.4 * part["rated_N"]) / peak, 2)
    result["note"] = part.get("note", "")
    return result


def plot_case(history: dict, path: Path, title: str, wings: int) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = history["time_s"]
    window = t <= t[0] + 0.5
    fig, axes = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    for w in range(wings):
        axes[0].plot(t[window], history[f"w{w}_pushrod_force_N"][window], label=f"wing {w} pushrod force (+ compression)")
        axes[1].plot(t[window], history[f"w{w}_pushrod_torque_Nm"][window], label=f"wing {w} pushrod torque")
        axes[1].plot(t[window], history[f"w{w}_spring_torque_Nm"][window], "--", label=f"wing {w} spring torque")
        axes[2].plot(t[window], history[f"w{w}_angle_deg"][window], label=f"wing {w} angle")
    axes[0].axhline(0, color="k", lw=0.5)
    axes[0].set_ylabel("N")
    axes[1].set_ylabel("N m")
    axes[2].set_ylabel("deg")
    axes[2].set_xlabel("time [s]")
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=7, loc="upper right")
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("design", type=Path, help="design file (airframe + parts)")
    parser.add_argument("--out", type=Path, required=True, help="output folder")
    parser.add_argument("--cases", default="cruise,climb_full,pull_up")
    parser.add_argument("--cli", type=Path, default=CLI, help="stand-alone simulator executable")
    parser.add_argument("--kit", action="store_true", help="use the exported wing spar tube for the current kits")
    parser.add_argument("--reuse", action="store_true", help="reuse existing flight_linkage.csv files")
    args = parser.parse_args()

    design = json.loads(args.design.read_text())
    airframe = (ROOT / design["airframe"]).resolve()
    model = json.loads(airframe.read_text())
    max_frequency = model["drive"].get("speed_control", {}).get("max_frequency", 11.5)
    if args.kit:
        if "_layout" not in model or model["name"] not in ("bird3", "bird3b"):
            parser.error("--kit needs a current bird3 or bird3b airframe")
        # Keep the historical solid-rod reference designs intact. Only this
        # screening run substitutes the section of the actual kit root spar.
        kit = json.loads((ROOT / "results/generative/frame_kit/kit_parts.json").read_text(encoding="utf-8"))
        sizes = {p["stock"] for p in kit if p["name"] in ("WingL_SparTube", "WingR_SparTube")}
        if len(sizes) != 1:
            raise ValueError("Expected matching spar tube stock")
        stock = sizes.pop()
        outside, inside = stock.removeprefix("CFRP tube ").removesuffix(" mm").split(" x ")
        spar = next(p for p in design["parts"] if p["name"] == "wing spar root in bending")
        spar.update(d_mm=float(outside), di_mm=float(inside), note=f"{stock} at the socket exit (CAD kit)")
        design["name"] = f"{model['name']} frame kit ({model['_layout']['mass_g']:.1f} g, " \
                         f"{model['drive']['motor']['gear_ratio']:g}:1)"
        if model["name"] == "bird3":
            for part in design["parts"]:
                if part["name"] == "rocker bearings":
                    part["note"] = part["note"].replace("MR106ZZ", "MF106ZZ")
                if part["name"] == "crank journal bearings":
                    part["note"] = part["note"].replace("MR104ZZ", "MF104ZZ / MR104")
    args.out.mkdir(parents=True, exist_ok=True)
    summary = {"design": design["name"], "airframe": design["airframe"], "cases": {}}
    worst = {}
    lines = [f"# Linkage loads and strength: {design['name']}", "",
             f"Airframe `{design['airframe']}`.  Pushrod force + = compression (rod pushes the wing up).", ""]
    if args.kit:
        lines += [f"Simulation screening only. Section: {stock}. Remaining dimensions, material properties "
                  f"and bearing ratings are reference assumptions from `{args.design.name}`, not a structural "
                  f"qualification. The climb case is limited to {max_frequency:g} Hz.", ""]
    for case in args.cases.split(","):
        case_dir = args.out / case
        csv_path = case_dir / "flight_linkage.csv"
        if not (args.reuse and csv_path.exists()):
            csv_path = run_case(airframe, case, case_dir, max_frequency, args.cli.resolve())
        history = read_history(csv_path)
        wings = len([k for k in history if k.endswith("_pushrod_force_N")])
        stats = [wing_statistics(history, w) for w in range(wings)]
        plot_case(history, args.out / f"{case}.png", f"{design['name']}: {LOAD_CASES[case]['label']}", wings)
        summary["cases"][case] = {"wings": [{k: v for k, v in s.items() if not k.startswith("per_beat")} for s in stats]}
        lines += [f"## {LOAD_CASES[case]['label']}", "",
                  "| wing | compression peak N | tension peak N | mean N | alternating N | reversals / beat | dF/dt peak N/ms | wing accel. peak rad/s^2 | wing jerk peak rad/s^3 | spring torque peak N m |",
                  "|---|---|---|---|---|---|---|---|---|---|"]
        for w, s in enumerate(stats):
            lines.append(f"| {w} | {s['compression_peak_N']:.1f} | {s['tension_peak_N']:.1f} | {s['mean_N']:.1f} | {s['alternating_N']:.1f} | "
                         f"{s['reversals_per_wingbeat']:.1f} | {s['force_rate_peak_N_per_ms']:.2f} | {s['wing_acceleration_peak_rad_s2']:.0f} | "
                         f"{s['wing_jerk_peak_rad_s3']:.3g} | {s['spring_torque_peak_Nm']:.2f} |")
        lines.append("")
        for part in design["parts"]:
            for w, s in enumerate(stats):
                result = check_part(part, s)
                key = part["name"]
                previous = worst.get(key)
                def factor(r):
                    values = [v for v in (r.get("static_factor"), r.get("fatigue_factor"), r.get("buckling_factor"), r.get("pv_factor")) if v]
                    return min(values) if values else 1e9
                if previous is None or factor(result) < factor(previous):
                    result["case"] = case
                    result["wing"] = w
                    worst[key] = result
    lines += ["## Strength of the parts (worst case over all load cases and wings)", "",
              "| part | idealisation | material | peak stress MPa | static | fatigue (Goodman) | buckling | PV | case | note |",
              "|---|---|---|---|---|---|---|---|---|---|"]
    for part in design["parts"]:
        r = worst[part["name"]]
        def show(v):
            return "-" if v is None else f"{v:.2f}"
        stress = "-" if r.get("peak_stress_MPa") is None else f"{r['peak_stress_MPa']:.0f}"
        if r.get("peak_load_N") is not None:
            stress = f"{r['peak_load_N']:.0f} N"
        fatigue = show(r.get('fatigue_factor'))
        if r.get("L10_hours") is not None:
            fatigue = f"L10 {r['L10_hours']:.0f} h"
        lines.append(f"| {r['part']} | {r['idealisation']} | {r['material']} | {stress} | {show(r.get('static_factor'))} | "
                     f"{fatigue} | {show(r.get('buckling_factor'))} | {show(r.get('pv_factor'))} | {r['case']} | {r['note']} |")
    lines += ["", "Factors are strength / stress (>= 1.5 static and >= 1.3 fatigue wanted).  Materials (assumed):", ""]
    for name, m in MATERIALS.items():
        lines.append(f"- `{name}`: Su {m['Su']:.0f} MPa, Se {m['Se']:.0f} MPa ({m['note']})")
    summary["parts"] = list(worst.values())
    (args.out / "report.md").write_text("\n".join(lines) + "\n")
    (args.out / "summary.json").write_text(json.dumps(summary, indent=1))
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    sys.exit(main())
