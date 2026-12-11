#!/usr/bin/env python3
"""Plots the CSV files written by `ornithopter_cli` (needs matplotlib).

    python tools/plot_results.py --results results

For every CSV that exists in the results folder a PNG with the same base name is written:

    lift_table_fixed_speed.csv + lift_table_self_propelled.csv  ->  lift_table_comparison.png
    frequency_sweep.csv                                         ->  frequency_sweep.png
    torque_trace.csv                                            ->  torque_trace.png
    flight/flight_history.csv                                   ->  flight/flight_history.png
"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path


def read_columns(path: Path) -> dict[str, list[float]]:
    """A CSV file as a dictionary of columns; cells that are not numbers become NaN."""
    columns: dict[str, list[float]] = {}
    with path.open(newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        for name in reader.fieldnames or []:
            columns[name] = []
        for row in reader:
            for name, cell in row.items():
                if name is None:
                    continue
                try:
                    columns[name].append(float(cell))
                except (TypeError, ValueError):
                    columns[name].append(float("nan"))
    return columns


def new_figure(rows: int, height_per_row: float = 2.2, width: float = 9.0):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    figure, axes = plt.subplots(rows, 1, figsize=(width, height_per_row * rows + 0.8), sharex=True)
    if rows == 1:
        axes = [axes]
    return figure, list(axes)


def save(figure, path: Path) -> None:
    figure.tight_layout()
    figure.savefig(path, dpi=130)
    import matplotlib.pyplot as plt

    plt.close(figure)
    print("written:", path)


def plot_lift_tables(fixed_csv: Path, equilibrium_csv: Path, out_png: Path) -> None:
    figure, (top, bottom) = new_figure(2, height_per_row=2.8)
    legacy_drawn = False
    for path, label, colour in (
        (fixed_csv, "new model on a mount at the cruise condition (speed and attitude of level flight)", "tab:blue"),
        (equilibrium_csv, "new model at its self-propelled speed (thrust = drag)", "tab:green"),
    ):
        if not path.is_file():
            continue
        data = read_columns(path)
        frequency = data["frequency_hz"]
        if not legacy_drawn:
            top.plot(frequency, data["legacy_table_lift_N"], "k--o", label="old table (lift_drag_plugin.cpp)")
            legacy_drawn = True
        top.plot(frequency, data["model_lift_N"], "-o", color=colour, label=label)
        bottom.plot(frequency, data["difference_N"], "-o", color=colour, label=label)
    top.set_ylabel("cycle-averaged lift [N]")
    top.axhline(0.4080716 * 9.81, color="grey", linewidth=0.8, linestyle=":")
    top.text(8.05, 0.4080716 * 9.81 + 0.18, "weight", color="grey", fontsize=8, ha="right")
    top.legend(fontsize=8)
    top.grid(True, alpha=0.3)
    bottom.set_ylabel("new - old [N]")
    bottom.set_xlabel("flapping frequency [Hz]")
    bottom.axhline(0.0, color="k", linewidth=0.8)
    bottom.grid(True, alpha=0.3)
    save(figure, out_png)


def plot_sweep(sweep_csv: Path, out_png: Path) -> None:
    data = read_columns(sweep_csv)
    frequency = data["measured_frequency_hz"]
    figure, (forces, torque, power) = new_figure(3)
    forces.plot(frequency, data["lift_N"], "-o", label="lift")
    forces.plot(frequency, data["thrust_N"], "-o", label="thrust (net of drag)")
    forces.set_ylabel("cycle average [N]")
    forces.legend(fontsize=8)
    forces.grid(True, alpha=0.3)
    torque.plot(frequency, [1000.0 * value for value in data["motor_torque_mean_Nm"]], "-o", label="mean")
    torque.plot(frequency, [1000.0 * value for value in data["motor_torque_rms_Nm"]], "-o", label="rms")
    torque.plot(frequency, [1000.0 * value for value in data["motor_torque_peak_Nm"]], "-o", label="peak")
    torque.set_ylabel("motor torque [mN m]")
    torque.legend(fontsize=8)
    torque.grid(True, alpha=0.3)
    power.plot(frequency, data["electrical_power_W"], "-o", label="electrical")
    power.plot(frequency, data["mechanical_power_W"], "-o", label="at the crank")
    power.set_ylabel("power [W]")
    power.set_xlabel("flapping frequency [Hz]")
    power.legend(fontsize=8)
    power.grid(True, alpha=0.3)
    save(figure, out_png)


def plot_torque_trace(trace_csv: Path, out_png: Path) -> None:
    data = read_columns(trace_csv)
    beats = sorted(set(data["wingbeat"]))
    shown = beats[-4:-1] if len(beats) >= 4 else beats  # the last complete wingbeats
    figure, (torque, angle) = new_figure(2, height_per_row=2.6, width=8.0)
    for beat in shown:
        rows = [index for index, value in enumerate(data["wingbeat"]) if value == beat]
        phase = [data["phase"][index] for index in rows]
        torque.plot(phase, [1000.0 * data["motor_torque_Nm"][index] for index in rows], label=f"wingbeat {int(beat)}")
        angle.plot(phase, [57.29578 * data["left_wing_angle_rad"][index] for index in rows])
        angle.plot(phase, [57.29578 * data["wing_angle_demand_rad"][index] for index in rows], "k:", linewidth=0.8)
    torque.set_ylabel("motor torque [mN m]")
    torque.legend(fontsize=8)
    torque.grid(True, alpha=0.3)
    angle.set_ylabel("wing angle [deg]\n(dotted: linkage demand)")
    angle.set_xlabel("phase of the wingbeat (crank revolution)")
    angle.grid(True, alpha=0.3)
    save(figure, out_png)


def plot_flight(history_csv: Path, out_png: Path) -> None:
    data = read_columns(history_csv)
    time = data["time_s"]
    figure, (height, attitude, speed, frequency, tail) = new_figure(5, height_per_row=1.9)
    height.plot(time, data["z_m"], label="height")
    height.plot(time, data["height_setpoint_m"], "k--", linewidth=0.8, label="setpoint")
    height.set_ylabel("height [m]")
    height.legend(fontsize=8)
    attitude.plot(time, data["pitch_up_deg"], label="pitch (nose up +)")
    attitude.plot(time, data["roll_right_deg"], label="roll (right wing down +)")
    attitude.plot(time, data["heading_deg"], label="heading (left +)", linewidth=0.8)
    attitude.set_ylabel("attitude [deg]")
    attitude.legend(fontsize=8, ncol=3)
    speed.plot(time, data["airspeed_mps"])
    speed.set_ylabel("airspeed [m/s]")
    frequency.plot(time, data["frequency_setpoint_hz"], "k--", linewidth=0.8, label="commanded")
    frequency.plot(time, data["crank_speed_hz"], label="crank")
    frequency.set_ylabel("flapping [Hz]")
    frequency.legend(fontsize=8)
    tail.plot(time, data["elevator_command_deg"], label="elevator command")
    tail.plot(time, data["differential_command_deg"], label="differential command")
    tail.set_ylabel("tail [deg]")
    tail.set_xlabel("time [s]")
    tail.legend(fontsize=8)
    for axis in (height, attitude, speed, frequency, tail):
        axis.grid(True, alpha=0.3)
    save(figure, out_png)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--results", type=Path, default=Path("results"), help="folder with the CSV files")
    arguments = parser.parse_args()
    results: Path = arguments.results

    fixed = results / "lift_table_fixed_speed.csv"
    equilibrium = results / "lift_table_self_propelled.csv"
    if fixed.is_file() or equilibrium.is_file():
        plot_lift_tables(fixed, equilibrium, results / "lift_table_comparison.png")
    if (results / "frequency_sweep.csv").is_file():
        plot_sweep(results / "frequency_sweep.csv", results / "frequency_sweep.png")
    if (results / "torque_trace.csv").is_file():
        plot_torque_trace(results / "torque_trace.csv", results / "torque_trace.png")
    for history in sorted(results.glob("**/flight_history.csv")):
        plot_flight(history, history.with_suffix(".png"))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
