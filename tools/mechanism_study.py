#!/usr/bin/env python3
"""Flapping-mechanism design study for bird3 (and a template for your own airframe).

The study runs the stand-alone simulator (ornithopter_cli) on variants of a base airframe:

  stage A  kinematics: stroke amplitude, stroke bias and quick-return ratio of the four-bar.
           For each, the level-flight trim at the design speed (prescribed flapping, full physics)
           gives the flapping frequency and the aerodynamic power.
  stage B  drive train: gear ratio and hinge-spring stiffness for the best kinematics.  Each variant
           runs on a wind-tunnel mount at its trim point with the motor, speed controller and linkage
           model: electrical power, motor current, motor torque peak, pushrod force peak.
  stage C  free flight of the short list with all controllers (level flight, full-power climb, glide
           with the motor off) and the comparison with the v2 mechanism.

Everything is written to --out (default results/mechanism): CSV tables, a markdown summary and plots
(matplotlib, optional).  Example:

    python tools/mechanism_study.py --cli build/core/ornithopter_cli.exe --stages ABC

The script never changes the base airframe; variants are written to --work.
"""
from __future__ import annotations

import argparse
import copy
import csv
import json
import math
import os
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

# --------------------------------------------------------------------------------------------- helpers


def run_cli(cli: Path, args: list[str], airframe: dict | None, work: Path, timeout: float = 900.0) -> tuple[int, str]:
    command = [str(cli)] + args
    if airframe is not None:
        path = work / f"{airframe['name']}.json"
        path.write_text(json.dumps(airframe, indent=1))
        command += ["--airframe", str(path)]
    result = subprocess.run(command, cwd=work, capture_output=True, text=True, timeout=timeout)
    return result.returncode, result.stdout + result.stderr


TRIM_LINE = re.compile(
    r"^\s*([\d.]+)\s+([-\d.]+)\s+([\d.]+)\s+([-\d.]+)\s+([\d.]+)\s+([\d.]+)\s+([-\d.]+)\s+([-\d.]+)\s+(.*)$")
DRIVE_LINE = re.compile(
    r"^\s*([\d.]+)\s+([\d.]+)\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+) /\s+([-\d.]+) /\s+([-\d.]+)\s+([\d.]+)\s+([-\d.]+)\s+([-\d.]+)\s+([\d.]+)\s*$")
MECHANISM = {
    "crank": re.compile(r"crank radius ([\d.]+), pushrod ([\d.]+), lever ([\d.]+), hinge at \(([-\d.]+), ([-\d.]+)\), "
                        r"branch (-?\d+), lever angle ([-\d.]+) deg"),
    "stroke": re.compile(r"stroke ([-\d.]+) \.\. ([-\d.]+) deg"),
    "ratio": re.compile(r"downstroke / upstroke time ([\d.]+)"),
    "mu": re.compile(r"smallest transmission angle ([\d.]+) deg"),
    "force": re.compile(r"largest pushrod force per N m of hinge torque ([\d.]+) N"),
    "phase": re.compile(r"phase of the right wing behind the left ([-\d.]+) deg"),
}
FLY_KEYS = ["height_error_m", "pitch_up_deg", "roll_right_deg", "roll_peak_deg", "airspeed_mps", "flap_frequency_hz",
            "electrical_power_W", "motor_current_rms_A", "pushrod_force_peak_N", "state_of_charge"]


def physics_args(physics: str) -> list[str]:
    return ["--physics", "full" if physics == "full" else "quasi-steady"]


# ------------------------------------------------------------------------------------------- designs


def wing_axis_inertia(airframe: dict, joint_name: str) -> float:
    """Moment of inertia of a wing link about its hinge axis (parallel-axis theorem, link frame)."""
    for link in airframe["links"]:
        joint = link.get("joint")
        if joint and joint.get("name") == joint_name:
            axis = joint.get("axis", [1, 0, 0])
            norm = math.sqrt(sum(a * a for a in axis))
            axis = [a / norm for a in axis]
            inertia = link["inertia"]
            matrix = [[inertia["ixx"], inertia.get("ixy", 0.0), inertia.get("ixz", 0.0)],
                      [inertia.get("ixy", 0.0), inertia["iyy"], inertia.get("iyz", 0.0)],
                      [inertia.get("ixz", 0.0), inertia.get("iyz", 0.0), inertia["izz"]]]
            own = sum(axis[i] * matrix[i][j] * axis[j] for i in range(3) for j in range(3))
            com = link.get("com", [0, 0, 0])
            along = sum(c * a for c, a in zip(com, axis))
            distance_squared = sum(c * c for c in com) - along * along
            return own + link["mass"] * distance_squared
    raise KeyError(joint_name)


def make_design(base: dict, name: str, design: dict) -> dict:
    """A variant of the base airframe with the mechanism described by `design`."""
    airframe = copy.deepcopy(base)
    airframe["name"] = name
    drive = airframe["drive"]
    drive["layout"] = design.get("layout", "dual_crank")
    if "four_bar" in design:
        drive["four_bar"] = copy.deepcopy(design["four_bar"])  # explicit geometry, used as given
    elif design.get("ratio") is None:
        # Hinge straight above the crank, lever square to the ground line at mid-stroke (v2's rule): the
        # quick-return ratio is what this geometry gives (about 0.92), with the best transmission angle.
        drive["four_bar"] = {
            "design": "symmetric",
            "amplitude": math.radians(design["amplitude_deg"]),
            "mid_stroke": math.radians(design.get("mid_deg", 0.0)),
            "rocker_length": design.get("lever_mm", 20.0) / 1000.0,
            "hinge_distance": design.get("hinge_v_mm", 33.65) / 1000.0,
        }
    else:
        drive["four_bar"] = {
            "design": "target",
            "amplitude": math.radians(design["amplitude_deg"]),
            "mid_stroke": math.radians(design.get("mid_deg", 0.0)),
            "downstroke_ratio": design["ratio"],
            "rocker_length": design.get("lever_mm", 20.0) / 1000.0,
            "hinge_u": design.get("hinge_u_mm", 0.0) / 1000.0,
            "hinge_v": design.get("hinge_v_mm", 33.65) / 1000.0,
        }
    if "gear" in design:
        drive["motor"]["gear_ratio"] = design["gear"]
    drive["linkage"]["spring_stiffness"] = design.get("spring", 0.0)
    drive["linkage"]["spring_rest_angle"] = math.radians(design.get("spring_rest_deg", 0.0))
    if "max_frequency" in design:
        drive["speed_control"]["max_frequency"] = design["max_frequency"]
    # Wing joint limits wide enough for the stroke (plus margin for the linkage compliance).
    limit = math.radians(abs(design.get("mid_deg", 0.0)) + design["amplitude_deg"] + 12.0)
    driven = {j["joint"] for j in drive["joints"]}
    for link in airframe["links"]:
        joint = link.get("joint")
        if joint and joint.get("name") in driven:
            joint["lower"] = -max(limit, -joint.get("lower", -limit))
            joint["upper"] = max(limit, joint.get("upper", limit))
    for key, value in design.get("extra_mass", {}).items():
        for link in airframe["links"]:
            if link["name"] == key:
                link["mass"] += value
    return airframe


def apply_trim(airframe: dict, trim: dict, frequency_factor: float = 1.08) -> dict:
    airframe = copy.deepcopy(airframe)
    pitch = math.radians(trim["pitch_deg"])
    airframe["launch"]["start_pitch_up"] = pitch
    airframe["controller"]["pitch"]["trim_setpoint"] = pitch
    airframe["controller"]["pitch"]["trim_deflection"] = math.radians(trim["elevator_deg"])
    airframe["controller"]["height"]["trim_frequency"] = round(trim["frequency"] * frequency_factor, 3)
    return airframe


# -------------------------------------------------------------------------------------------- runs


class Study:
    def __init__(self, cli: Path, work: Path, out: Path, physics: str, speed: float, jobs: int):
        self.cli = cli
        self.work = work
        self.out = out
        self.physics = physics
        self.speed = speed
        self.jobs = jobs
        work.mkdir(parents=True, exist_ok=True)
        out.mkdir(parents=True, exist_ok=True)

    def mechanism(self, airframe: dict) -> dict | None:
        code, text = run_cli(self.cli, ["mechanism"], airframe, self.work)
        if code != 0:
            return None
        info: dict = {}
        m = MECHANISM["crank"].search(text)
        if not m:
            return None
        info.update(crank_mm=float(m.group(1)), pushrod_mm=float(m.group(2)), lever_mm=float(m.group(3)),
                    hinge_u_mm=float(m.group(4)), hinge_v_mm=float(m.group(5)), lever_angle_deg=float(m.group(7)))
        m = MECHANISM["stroke"].search(text)
        info.update(stroke_min_deg=float(m.group(1)), stroke_max_deg=float(m.group(2)))
        info["downstroke_ratio"] = float(MECHANISM["ratio"].search(text).group(1))
        info["min_transmission_deg"] = float(MECHANISM["mu"].search(text).group(1))
        info["pushrod_force_per_torque"] = float(MECHANISM["force"].search(text).group(1))
        info["phase_deg"] = float(MECHANISM["phase"].search(text).group(1))
        return info

    def trim(self, airframe: dict, speed: float | None = None, extra: list[str] | None = None) -> dict:
        speed = self.speed if speed is None else speed
        args = ["trim", "--from", str(speed), "--to", str(speed), "--no-lateral",
                "--out", str(self.work / f"{airframe['name']}_trim.csv")] + physics_args(self.physics) + (extra or [])
        code, text = run_cli(self.cli, args, airframe, self.work)
        for line in text.splitlines():
            m = TRIM_LINE.match(line)
            if m:
                values = [float(v) for v in m.groups()[:8]]
                return dict(speed=values[0], pitch_deg=values[1], frequency=values[2], elevator_deg=values[3],
                            aero_power_W=values[4], strouhal=values[5], trim_result=m.group(9).strip())
        return dict(trim_result="failed: " + text.strip().splitlines()[-1] if text.strip() else "failed")

    def mount(self, airframe: dict, trim: dict, frequency: float | None = None) -> dict:
        f = trim["frequency"] if frequency is None else frequency
        args = ["drive", "--from", f"{f:.4f}", "--to", f"{f:.4f}", "--step", "1", "--speed", str(trim["speed"]),
                "--pitch-deg", str(trim["pitch_deg"]), "--elevator-deg", str(trim["elevator_deg"]),
                "--settle", "2", "--average", "2", "--out", str(self.work / f"{airframe['name']}_mount.csv")]
        args += physics_args(self.physics)
        code, text = run_cli(self.cli, args, airframe, self.work)
        for line in text.splitlines():
            m = DRIVE_LINE.match(line)
            if m:
                v = [float(x) for x in m.groups()]
                return dict(mount_frequency=v[1], mount_lift_N=v[2], mount_thrust_N=v[3],
                            motor_torque_mean_mNm=v[4], motor_torque_rms_mNm=v[5], motor_torque_peak_mNm=v[6],
                            current_rms_A=v[7], mechanical_power_W=v[8], electrical_power_W=v[9],
                            pushrod_peak_N=v[10])
        return dict(mount_error=text.strip().splitlines()[-1] if text.strip() else "failed")

    def fly(self, airframe: dict, tag: str, duration: float = 30.0, window: float = 10.0,
            extra: list[str] | None = None) -> dict:
        out_dir = self.work / f"fly_{airframe['name']}_{tag}"
        out_dir.mkdir(exist_ok=True)
        args = ["fly", "--duration", str(duration), "--summary-window", str(window), "--out-dir", str(out_dir)]
        args += physics_args(self.physics) + (extra or [])
        code, text = run_cli(self.cli, args, airframe, self.work)
        result: dict = {"exit": code, "out_dir": str(out_dir)}
        for key in FLY_KEYS:
            m = re.search(rf"{key} = ([-\d.]+)", text)
            if m:
                result[key] = float(m.group(1))
        if "flight ended" in text:
            result["crashed"] = text.split("flight ended")[1].splitlines()[0].strip()
        return result

    def parallel(self, function, items):
        with ThreadPoolExecutor(max_workers=self.jobs) as pool:
            return list(pool.map(function, items))


def history(out_dir: str) -> list[dict]:
    path = Path(out_dir) / "flight_history.csv"
    if not path.exists():
        return []
    with path.open(newline="") as handle:
        return [{k: float(v) for k, v in row.items()} for row in csv.DictReader(handle)]


def write_table(path: Path, rows: list[dict]) -> None:
    keys: list[str] = []
    for row in rows:
        for key in row:
            if key not in keys:
                keys.append(key)
    with path.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=keys)
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


def markdown_table(rows: list[dict], columns: list[tuple[str, str, str]]) -> str:
    lines = ["| " + " | ".join(title for _, title, _ in columns) + " |",
             "|" + "|".join("---" for _ in columns) + "|"]
    for row in rows:
        cells = []
        for key, _, fmt in columns:
            value = row.get(key, "")
            cells.append(format(value, fmt) if isinstance(value, (int, float)) and fmt else str(value))
        lines.append("| " + " | ".join(cells) + " |")
    return "\n".join(lines)


# ------------------------------------------------------------------------------------------- stages


def stage_a(study: Study, base: dict) -> list[dict]:
    """Kinematics: trim of every (amplitude, bias, quick-return) combination."""
    candidates = []
    for amplitude in [17.5, 20.0, 22.5, 25.0, 27.5]:
        for mid in [0.0, 4.0, 8.0]:
            for ratio in [None, 1.0]:
                # None: v2's rule (lever square to the ground line at mid-stroke, quick return ~0.9);
                # 1.0: centric crank-rocker (equal down- and upstroke time), hinge straight above the crank.
                design = {"amplitude_deg": amplitude, "mid_deg": mid, "ratio": ratio, "lever_mm": 20.0}
                if ratio is not None:
                    design["hinge_u_mm"] = 0.0
                candidates.append(design)

    def evaluate(design: dict) -> dict:
        name = "A_{:.1f}_{:+.0f}_{}".format(design["amplitude_deg"], design["mid_deg"],
                                            "nat" if design["ratio"] is None else f"{design['ratio']:.2f}")
        airframe = make_design(base, name, design)
        row = {"name": name, **{k: v for k, v in design.items()}}
        info = study.mechanism(airframe)
        if info is None:
            row["trim_result"] = "no crank-rocker"
            return row
        row.update(info)
        row.update(study.trim(airframe))
        return row

    rows = study.parallel(evaluate, candidates)
    write_table(study.out / "stage_a_kinematics.csv", rows)
    return rows


def stage_b(study: Study, base: dict, kinematics: list[dict], gears: list[float], spring_factors: list[float],
            spring_rest_deg: float) -> list[dict]:
    """Drive train on the mount at the trim point."""
    inertia = wing_axis_inertia(base, base["drive"]["joints"][0]["joint"])
    candidates = []
    for kin in kinematics:
        for gear in gears:
            for factor in spring_factors:
                design = {k: kin[k] for k in ("amplitude_deg", "mid_deg", "ratio", "lever_mm") if k in kin}
                if kin.get("ratio") is not None:
                    design["hinge_u_mm"] = kin.get("hinge_u_mm", 0.0)
                design["gear"] = gear
                omega = 2.0 * math.pi * kin["frequency"]
                design["spring"] = round(factor * inertia * omega * omega, 3)
                design["spring_rest_deg"] = spring_rest_deg if factor > 0 else 0.0
                design["spring_factor"] = factor
                design["trim"] = {k: kin[k] for k in ("speed", "pitch_deg", "frequency", "elevator_deg")}
                candidates.append(design)

    def evaluate(design: dict) -> dict:
        name = "B_{:.1f}_{:+.0f}_{}_g{:.0f}_k{:.2f}".format(
            design["amplitude_deg"], design["mid_deg"], "nat" if design.get("ratio") is None else design["ratio"],
            design["gear"], design["spring_factor"])
        trim = design.pop("trim")
        airframe = make_design(base, name, design)
        row = {"name": name, **design, "trim_frequency": trim["frequency"], "trim_pitch_deg": trim["pitch_deg"]}
        row.update(study.mount(airframe, trim))
        return row

    rows = study.parallel(evaluate, candidates)
    write_table(study.out / "stage_b_drive.csv", rows)
    return rows


def climb_rate(rows: list[dict], start: float, end: float) -> float:
    selected = [r for r in rows if start <= r["time_s"] <= end]
    if len(selected) < 2:
        return float("nan")
    return (selected[-1]["z_m"] - selected[0]["z_m"]) / (selected[-1]["time_s"] - selected[0]["time_s"])


def matched_level_flight(study: Study, airframe: dict, trim: dict, label: str, iterations: int = 2,
                         fly_extra: list[str] | None = None, trim_extra: list[str] | None = None) -> tuple[dict, dict]:
    """30 s level flight with the pitch trim adjusted until the airspeed matches the design speed.

    The pitch loop holds speed through its set point (trim_setpoint + speed_gain (V - V_ref)), so the
    speed settles where the free-flight equilibrium pitch meets that line.  Free flight needs a little
    more pitch than the fixed-path trim (the body heaves and pitches with every wingbeat), so the set
    point is corrected from the measured pitch and the slope of the trim pitch over speed.
    """
    pitch_cfg = airframe["controller"]["pitch"]
    speed_ref = pitch_cfg.get("speed_reference", study.speed)
    slower = study.trim(airframe, study.speed - 0.5, extra=trim_extra)
    faster = study.trim(airframe, study.speed + 0.5, extra=trim_extra)
    slope = -0.02
    if "pitch_deg" in slower and "pitch_deg" in faster:
        slope = math.radians(faster["pitch_deg"] - slower["pitch_deg"]) / 1.0
    result: dict = {}
    for iteration in range(iterations + 1):
        result = study.fly(airframe, f"level{iteration}", duration=30.0, window=10.0, extra=fly_extra)
        if "airspeed_mps" not in result or abs(result["airspeed_mps"] - speed_ref) < 0.05 or iteration == iterations:
            break
        pitch = math.radians(result["pitch_up_deg"])
        airframe = copy.deepcopy(airframe)
        airframe["controller"]["pitch"]["trim_setpoint"] = pitch + slope * (speed_ref - result["airspeed_mps"])
        airframe["launch"]["start_pitch_up"] = airframe["controller"]["pitch"]["trim_setpoint"]
        airframe["controller"]["height"]["trim_frequency"] = round(result.get("flap_frequency_hz", 7.0), 3)
    return result, airframe


def stage_c(study: Study, base: dict, designs: list[tuple[str, dict]], glide_height: float = 40.0) -> list[dict]:
    """Free flight of the short list: level flight at the design speed, full-power climb, glide with the
    motor off (from glide_height)."""

    def evaluate(item: tuple[str, dict]) -> dict:
        label, design = item
        slug = re.sub(r"[^A-Za-z0-9_.-]+", "_", label).strip("_")
        if design.get("v2"):
            airframe = copy.deepcopy(base)
            airframe["name"] = slug
        else:
            airframe = make_design(base, slug, design)
        trim = study.trim(airframe)
        row: dict = {"design": label}
        info = study.mechanism(airframe)
        if info:
            row.update({k: info[k] for k in ("crank_mm", "pushrod_mm", "lever_mm", "stroke_min_deg", "stroke_max_deg",
                                             "downstroke_ratio", "min_transmission_deg", "pushrod_force_per_torque",
                                             "phase_deg")})
        row.update({"trim_" + k: v for k, v in trim.items() if k != "speed"})
        if "pitch_deg" in trim and not design.get("v2"):
            airframe = apply_trim(airframe, trim)
        level, airframe = matched_level_flight(study, airframe, trim, label)
        row.update({"level_" + k: v for k, v in level.items() if k not in ("out_dir",)})
        level_history = history(level["out_dir"])
        if level_history:
            tail = [r for r in level_history if r["time_s"] >= 20.0]
            pitches = [r["pitch_up_deg"] for r in tail]
            row["level_pitch_swing_deg"] = max(pitches) - min(pitches) if pitches else float("nan")
            row["level_elevator_deg"] = sum(r["elevator_command_deg"] for r in tail) / max(len(tail), 1)
        row["tuned_trim_setpoint_deg"] = math.degrees(airframe["controller"]["pitch"]["trim_setpoint"])
        row["tuned_trim_frequency"] = airframe["controller"]["height"]["trim_frequency"]

        # Climb at the speed controller's configured limit (what the pilot gets).
        limit = airframe["drive"]["speed_control"].get("max_frequency", 10.0)
        limited = study.fly(airframe, "climb_limit", duration=14.0, window=4.0, extra=["--frequency", str(limit)])
        row["climb_limit_frequency_hz"] = limited.get("flap_frequency_hz", float("nan"))
        row["climb_limit_rate_mps"] = climb_rate(history(limited["out_dir"]), 8.0, 14.0)
        row["climb_limit_power_W"] = limited.get("electrical_power_W", float("nan"))
        row["climb_limit_pushrod_peak_N"] = limited.get("pushrod_force_peak_N", float("nan"))

        # Full power: the speed controller is allowed far beyond the usual limit, so the motor runs at
        # full voltage and the gearing decides the frequency.
        climb_air = copy.deepcopy(airframe)
        climb_air["drive"]["speed_control"]["max_frequency"] = 16.0
        climb = study.fly(climb_air, "climb", duration=14.0, window=4.0, extra=["--frequency", "16"])
        climb_history = history(climb["out_dir"])
        row["climb_rate_mps"] = climb_rate(climb_history, 8.0, 14.0)
        row["climb_frequency_hz"] = climb.get("flap_frequency_hz", float("nan"))
        row["climb_power_W"] = climb.get("electrical_power_W", float("nan"))
        row["climb_current_rms_A"] = climb.get("motor_current_rms_A", float("nan"))
        row["climb_airspeed_mps"] = climb.get("airspeed_mps", float("nan"))
        row["climb_crashed"] = climb.get("crashed", "")

        glide_air = copy.deepcopy(airframe)
        glide_air["launch"]["start_position"] = [0.0, 0.0, glide_height]
        glide = study.fly(glide_air, "glide", duration=30.0, window=10.0, extra=["--motor-off-time", "12"])
        glide_history = history(glide["out_dir"])
        late = [r for r in glide_history if r["time_s"] >= 18.0]
        if len(late) > 2:
            row["glide_sink_mps"] = -climb_rate(glide_history, 18.0, late[-1]["time_s"])
            row["glide_airspeed_mps"] = sum(r["airspeed_mps"] for r in late) / len(late)
            row["glide_roll_peak_deg"] = max(abs(r["roll_right_deg"]) for r in late)
            row["glide_pitch_mean_deg"] = sum(r["pitch_up_deg"] for r in late) / len(late)
            headings = [math.radians(r["heading_deg"]) for r in late]
            unwrapped = [headings[0]]
            for value in headings[1:]:
                step = value - unwrapped[-1]
                step -= 2.0 * math.pi * round(step / (2.0 * math.pi))
                unwrapped.append(unwrapped[-1] + step)
            row["glide_turn_rate_deg_s"] = math.degrees(unwrapped[-1] - unwrapped[0]) / (late[-1]["time_s"] - late[0]["time_s"])
            row["glide_roll_mean_deg"] = sum(r["roll_right_deg"] for r in late) / len(late)
            row["glide_wing_angle_deg"] = sum(r["mean_flap_deg"] for r in late) / len(late)
            row["glide_duration_s"] = late[-1]["time_s"] - 12.0
        row["glide_crashed"] = glide.get("crashed", "")
        return row

    rows = study.parallel(evaluate, designs)
    write_table(study.out / "stage_c_flight.csv", rows)
    return rows


# --------------------------------------------------------------------------------------------- main


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--cli", type=Path, default=ROOT / "build/core/ornithopter_cli.exe"
                        if os.name == "nt" else ROOT / "build/core/ornithopter_cli")
    parser.add_argument("--base", type=Path, default=ROOT / "airframes/bird2/airframe.json")
    parser.add_argument("--out", type=Path, default=ROOT / "results/mechanism")
    parser.add_argument("--work", type=Path, default=ROOT / "build/mechanism_study")
    parser.add_argument("--physics", choices=["full", "quasi-steady"], default="full")
    parser.add_argument("--speed", type=float, default=10.5, help="design cruise speed [m/s]")
    parser.add_argument("--stages", default="ABC")
    parser.add_argument("--jobs", type=int, default=max(1, min(4, (os.cpu_count() or 2) - 1)))
    parser.add_argument("--short-list", type=Path, default=None,
                        help="JSON file with [[label, design], ...] for stage C (default: built in)")
    args = parser.parse_args()

    base = json.loads(args.base.read_text())
    study = Study(args.cli.resolve(), args.work.resolve(), args.out.resolve(), args.physics, args.speed, args.jobs)
    summary = [f"# Mechanism study ({args.physics} physics, design speed {args.speed} m/s)\n",
               f"Base airframe: `{args.base}`\n"]

    kinematics_rows: list[dict] = []
    if "A" in args.stages:
        kinematics_rows = stage_a(study, base)
        ok = [r for r in kinematics_rows if r.get("trim_result") == "level flight"]
        ok.sort(key=lambda r: r["aero_power_W"])
        summary.append("## Stage A: kinematics (level-flight trim, prescribed flapping)\n")
        summary.append(markdown_table(ok, [
            ("amplitude_deg", "amplitude [deg]", ".1f"), ("mid_deg", "bias [deg]", ".0f"),
            ("downstroke_ratio", "down/up time", ".2f"), ("min_transmission_deg", "min transmission [deg]", ".1f"),
            ("pushrod_force_per_torque", "pushrod N per N m", ".0f"), ("frequency", "f [Hz]", ".2f"),
            ("pitch_deg", "pitch [deg]", ".2f"), ("elevator_deg", "elevator [deg]", ".2f"),
            ("aero_power_W", "aero power [W]", ".2f")]))
        summary.append("")
    else:
        path = study.out / "stage_a_kinematics.csv"
        if path.exists():
            with path.open(newline="") as handle:
                for row in csv.DictReader(handle):
                    kinematics_rows.append({k: (float(v) if re.fullmatch(r"-?[\d.]+(e-?\d+)?", v or "") else
                                                (None if v == "" else v)) for k, v in row.items()})

    if "B" in args.stages and kinematics_rows:
        ok = [r for r in kinematics_rows if r.get("trim_result") == "level flight"
              and (r.get("min_transmission_deg") or 0) >= 40.0]
        ok.sort(key=lambda r: r["aero_power_W"])
        # The best (least aerodynamic power) kinematics of each stroke amplitude: a smaller stroke needs less
        # power in the air but a higher frequency, which the drive pays for.
        kinematics = []
        for amplitude in sorted({r["amplitude_deg"] for r in ok}):
            family = [r for r in ok if r["amplitude_deg"] == amplitude]
            if family:
                kinematics.append(family[0])
        kinematics = kinematics[:4]
        drive_rows = stage_b(study, base, kinematics, gears=[20.0, 24.0, 26.0, 28.0, 32.0],
                             spring_factors=[0.0, 0.5, 1.0, 1.25], spring_rest_deg=0.0)
        drive_rows = [r for r in drive_rows if "electrical_power_W" in r]
        drive_rows.sort(key=lambda r: r["electrical_power_W"])
        v2 = copy.deepcopy(base)
        v2["name"] = "v2_reference"
        v2_trim = study.trim(v2)
        v2_mount = study.mount(v2, v2_trim) if "pitch_deg" in v2_trim else {}
        summary.append("## Stage B: drive train on the mount at the trim point\n")
        if v2_mount:
            summary.append("v2 at its own trim point ({:.2f} Hz): {:.2f} W electrical, {:.2f} W mechanical, {:.2f} A rms, "
                           "motor torque peak {:.0f} mN m, pushrod peak {:.0f} N.\n".format(
                               v2_mount["mount_frequency"], v2_mount["electrical_power_W"],
                               v2_mount["mechanical_power_W"], v2_mount["current_rms_A"],
                               v2_mount["motor_torque_peak_mNm"], v2_mount["pushrod_peak_N"]))
        summary.append(markdown_table(drive_rows[:30], [
            ("amplitude_deg", "amplitude", ".1f"), ("mid_deg", "bias", ".0f"), ("ratio", "ratio", ""),
            ("gear", "gear", ".0f"), ("spring", "spring [N m/rad]", ".2f"), ("mount_frequency", "f [Hz]", ".2f"),
            ("electrical_power_W", "P el [W]", ".2f"), ("mechanical_power_W", "P mech [W]", ".2f"),
            ("current_rms_A", "I rms [A]", ".2f"), ("motor_torque_peak_mNm", "motor peak [mN m]", ".0f"),
            ("pushrod_peak_N", "pushrod peak [N]", ".0f"), ("mount_thrust_N", "thrust [N]", ".2f")]))
        summary.append("")

    if "C" in args.stages:
        if args.short_list:
            designs = json.loads(args.short_list.read_text())
        else:
            designs = default_short_list(base)
        flight_rows = stage_c(study, base, [tuple(d) for d in designs])
        summary.append("## Stage C: free flight (30 s level flight, full-power climb, glide with the motor off)\n")
        summary.append(markdown_table(flight_rows, [
            ("design", "design", ""), ("level_flap_frequency_hz", "f [Hz]", ".2f"),
            ("level_electrical_power_W", "P el [W]", ".2f"), ("level_motor_current_rms_A", "I rms [A]", ".2f"),
            ("level_pushrod_force_peak_N", "pushrod peak [N]", ".0f"), ("level_airspeed_mps", "V [m/s]", ".2f"),
            ("level_pitch_swing_deg", "pitch swing [deg]", ".1f"),
            ("climb_limit_rate_mps", "climb at f limit [m/s]", ".2f"), ("climb_rate_mps", "climb full power [m/s]", ".2f"),
            ("climb_frequency_hz", "f full power [Hz]", ".1f"),
            ("glide_sink_mps", "glide sink [m/s]", ".2f"), ("glide_turn_rate_deg_s", "glide turn rate [deg/s]", ".1f"),
            ("glide_wing_angle_deg", "glide wing angle [deg]", ".1f")]))
        summary.append("")

    (study.out / "summary.md").write_text("\n".join(summary) + "\n")
    print("\n".join(summary))
    print(f"written: {study.out}")
    return 0


def default_short_list(base: dict) -> list[list]:
    """v2 against the chosen v3 mechanism and its variants (see docs/mechanism_v3.md)."""
    v3 = {"amplitude_deg": 20.0, "mid_deg": 4.0, "ratio": 1.0, "lever_mm": 20.0, "hinge_u_mm": 0.0, "gear": 26.0,
          "spring": 2.0, "spring_rest_deg": -16.0, "max_frequency": 11.5, "extra_mass": {"dummy": 0.012}}
    return [
        ["v2 crank-rocker (bird2)", {"v2": True}],
        # v2's linkage with both pushrods on one crank pin on the plane of symmetry: the hinges sit 8.5 mm
        # to either side, 32.6 mm above the crank (what a single-crank build of v2 would be).
        ["v2 linkage on one crank pin", {"amplitude_deg": 20.05, "gear": 20.0, "layout": "single_crank",
                                         "four_bar": {"design": "explicit", "crank_radius": 0.0050000053,
                                                      "coupler_length": 0.0369231966, "rocker_length": 0.016,
                                                      "hinge_u": 0.0085, "hinge_v": 0.0325589, "branch": -1,
                                                      "lever_angle": -3.3969}}],
        ["v3 (bird3)", v3],
        ["v3, springs relaxed at -12 deg", dict(v3, spring_rest_deg=-12.0)],
        ["v3 without springs", dict(v3, spring=0.0, extra_mass={"dummy": 0.003})],
        ["v3 with 32:1 gearing", dict(v3, gear=32.0, max_frequency=10.0)],
    ]


if __name__ == "__main__":
    sys.exit(main())
