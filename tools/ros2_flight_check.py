#!/usr/bin/env python3
"""Exercise an installed ROS 2 Jazzy / Gazebo Harmonic ornithopter headlessly.

Source ROS and the colcon overlay first. Example:
    python3 tools/ros2_flight_check.py --model bird3 --restart --commands --out /path/to/logs

Uses a private Gazebo partition and a local ROS domain. Timings are simulated seconds
from the unidirectional /clock bridge. Only this test's launch process is stopped.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import signal
import statistics
import subprocess
import time
from collections import defaultdict
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Vector3
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float32


class Monitor:
    def __init__(self, node, model, launch, output):
        self.node = node
        self.launch = launch
        self.output = output
        self.model = model
        self.clock = 0.0
        self.samples = defaultdict(list)
        self.errors = []
        node.create_subscription(Clock, "/clock", self.tick, qos_profile_sensor_data)
        for field in ("height", "airspeed", "flap_frequency", "electrical_power", "state_of_charge", "wing_angle"):
            node.create_subscription(Float32, f"/{model}/telemetry/{field}",
                                     lambda msg, key=field: self.record(key, msg.data), qos_profile_sensor_data)
        node.create_subscription(Vector3, f"/{model}/telemetry/attitude", self.attitude, qos_profile_sensor_data)

    def tick(self, msg):
        self.clock = msg.clock.sec + msg.clock.nanosec / 1e9

    def record(self, key, value):
        if not math.isfinite(value):
            raise ValueError(f"Non-finite {key} at {self.clock:g} s")
        self.samples[key].append((self.clock, value))

    def attitude(self, msg):
        self.record("roll_deg", math.degrees(msg.x))
        self.record("pitch_deg", math.degrees(msg.y))

    def wait(self, predicate, what, timeout=45):
        deadline = time.monotonic() + timeout
        while not predicate():
            if self.launch.poll() is not None:
                raise RuntimeError("ros2 launch exited early; see launch.log")
            if time.monotonic() > deadline:
                raise TimeoutError(f"Waiting for {what} (clock={self.clock:.3f})")
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def until(self, target):
        self.wait(lambda: self.clock >= target, f"clock at {target:g} s", 30 + 8 * max(0, target - self.clock))

    def send(self, *command):
        # Run the installed command tool, not a mock or a direct call into the plugin.
        argv = ["ros2", "run", "ornithopter_sim", "ornithopter_cmd.py", "--model", self.model, *command]
        with subprocess.Popen(argv, stdout=self.output, stderr=subprocess.STDOUT) as process:
            self.wait(lambda: process.poll() is not None, " ".join(command), timeout=25)
            if process.returncode:
                raise RuntimeError(f"Command failed: {command}")

    def window(self, key, begin, end):
        data = [x for t, x in self.samples[key] if begin <= t < end]
        if len(data) < max(1, int((end - begin) * 20)):
            raise RuntimeError(f"Sparse {key} telemetry: {len(data)} samples in {begin:.3f}..{end:.3f} s")
        return data

    def check(self, ok, reason):
        if not ok:
            self.errors.append(reason)

    def start(self, z, restart):
        before = self.clock
        self.send("start")
        # Detect the discontinuity at the bird, rather than timing the ROS CLI process.
        def event():
            key = "airspeed" if restart else "height"
            for stamp, value in self.samples[key]:
                if stamp >= before and (value < 2.0 if restart else value > 0.8 * z):
                    return stamp
            return None

        self.wait(lambda: event() is not None or self.clock > before + 5, "start event")
        if event() is None:
            raise RuntimeError("Launch pose or velocity reset was not observed")
        return event()

    def flight(self, launch, duration, restart=False):
        z = launch["start_position"][2]
        t = self.start(z, restart)
        self.until(t + duration + 0.1)
        end = t + duration
        settled = max(t + 3, end - 10)
        mean = statistics.fmean
        h = self.window("height", t + 0.05, end)
        speed = self.window("airspeed", t + 0.05, t + 3)
        stats = {
            "restart": restart,
            "start_clock_s": round(t, 3),
            "duration_s": duration,
            "min_height_m": min(h),
            "max_height_m": max(h),
            "start_peak_speed_mps": max(speed),
            "start_peak_roll_deg": max(map(abs, self.window("roll_deg", t + 0.05, t + 3))),
            "start_peak_pitch_deg": max(map(abs, self.window("pitch_deg", t + 0.05, t + 3))),
            "initial_soc": self.window("state_of_charge", t + 0.05, t + 0.25)[0],
            "mean_window_s": end - settled,
            "height_m": mean(self.window("height", settled, end)),
            "airspeed_mps": mean(self.window("airspeed", settled, end)),
            "frequency_hz": mean(self.window("flap_frequency", settled, end)),
            "power_W": mean(self.window("electrical_power", settled, end)),
        }
        self.check(min(h) > z - 0.6 and max(h) < z + 0.9, "launch altitude excursion")
        self.check(stats["start_peak_speed_mps"] < launch["launch_speed"] + 2, "launch overspeed")
        self.check(stats["start_peak_pitch_deg"] < 20 and stats["start_peak_roll_deg"] < 20, "start attitude")
        self.check(abs(stats["height_m"] - z) < 0.3, "height hold")
        self.check(abs(stats["airspeed_mps"] - launch["launch_speed"]) < 0.7, "cruise airspeed")
        self.check(stats["frequency_hz"] > 1 and stats["power_W"] > 0, "motor running")
        return {k: round(v, 5) if isinstance(v, float) else v for k, v in stats.items()}

    def watch(self):
        """Check the installed monitor receives telemetry and exits on an interrupt."""
        path = Path(self.output.name).parent / "watch.log"
        cmd = ["ros2", "run", "ornithopter_sim", "ornithopter_cmd.py", "--model", self.model, "watch"]
        with path.open("w") as output:
            proc = subprocess.Popen(cmd, stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                self.wait(lambda: proc.poll() is not None or path.read_text().count("P avg") >= 3,
                          "watch output", timeout=20)
            finally:
                if proc.poll() is None:
                    os.killpg(proc.pid, signal.SIGINT)
                    proc.wait(timeout=10)
        log = path.read_text()
        samples = log.count("P avg")
        self.check(samples >= 3, "watch output")
        self.check(proc.returncode == 0 and "Traceback" not in log, "watch shutdown")
        return samples

    def commands(self, z):
        watch_samples = self.watch()
        self.send("height", str(z + 1))
        self.until(self.clock + 5)
        height = statistics.fmean(self.window("height", self.clock - 1, self.clock))
        self.check(abs(height - z - 1) < 0.4, "height command")
        self.send("sticks", "0.25", "0", "0")
        self.until(self.clock + 1)
        roll = statistics.fmean(self.window("roll_deg", self.clock - 0.4, self.clock))
        self.check(roll > 0.5, "roll command")
        self.send("sticks", "0", "0", "0")
        self.send("frequency", "7.5")
        self.until(self.clock + 4)
        freq = statistics.fmean(self.window("flap_frequency", self.clock - 2, self.clock))
        self.check(abs(freq - 7.5) < 0.5, "frequency command")
        self.send("hold", "on")
        self.until(self.clock + 3)
        captured = statistics.fmean(self.window("flap_frequency", self.clock - 1, self.clock))
        self.send("hold", "off")
        self.until(self.clock + 3)
        manual = statistics.fmean(self.window("flap_frequency", self.clock - 1, self.clock))
        self.check(abs(captured - manual) > 0.5 and abs(manual - 7.5) < 0.5, "hold on/off")
        return dict(height_m=round(height, 3), roll_deg=round(roll, 3), frequency_hz=round(freq, 3),
                    held_hz=round(captured, 3), manual_hz=round(manual, 3), watch_samples=watch_samples)

    def save(self, folder):
        with (folder / "samples.csv").open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["clock_s", "channel", "value"])
            for field, series in self.samples.items():
                writer.writerows((round(t, 6), field, value) for t, value in series)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", default="bird3")
    parser.add_argument("--world", default="flight_field")
    parser.add_argument("--model-path", type=Path)
    parser.add_argument("--duration", type=float, default=30.0)
    parser.add_argument("--restart", action="store_true", help="also test in-flight start after a 6 s first launch")
    parser.add_argument("--commands", action="store_true", help="exercise watch, height, roll, frequency and hold after cruise (bird3)")
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--domain", type=int, help="unused local DDS domain, defaults to a process-specific domain")
    args = parser.parse_args()
    if args.duration < 6:
        parser.error("use at least 6 simulated seconds")
    folder = args.out.resolve()
    folder.mkdir(parents=True, exist_ok=True)
    prefix = Path(get_package_share_directory("ornithopter_sim"))
    models = args.model_path.resolve() if args.model_path else prefix / "models"
    airframe = json.loads((models / args.model / "airframe.json").read_text())
    os.environ["GZ_PARTITION"] = f"ornithopter_check_{os.getpid()}"
    os.environ["ROS_DOMAIN_ID"] = str(args.domain if args.domain is not None else 30 + os.getpid() % 70)
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    os.environ["ROS_LOG_DIR"] = str(folder / "ros_logs")
    os.environ["TMPDIR"] = str(folder)
    command = ["ros2", "launch", "ornithopter_sim", "ornithopter.launch.py", "gui:=false",
               f"world:={args.world}", f"model:={args.model}"]
    if args.model_path:
        command.append(f"model_path:={models}")
    report = {"model": args.model, "world": args.world, "mass_g": round(sum(x["mass"] for x in airframe["links"]) * 1000, 3),
              "flights": []}
    rclpy.init()
    node = rclpy.create_node("ornithopter_flight_check")
    with (folder / "launch.log").open("w") as output:
        proc = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
        monitor = Monitor(node, args.model, proc, output)
        try:
            monitor.wait(lambda: monitor.clock > 0 and len(monitor.samples["height"]) > 20, "clock and telemetry")
            monitor.until(monitor.clock + 2)  # let the unpowered model settle onto the field
            report["prestart_height_m"] = round(monitor.samples["height"][-1][1], 4)
            if args.restart:
                report["flights"].append(monitor.flight(airframe["launch"], 6))
            report["flights"].append(monitor.flight(airframe["launch"], args.duration, restart=args.restart))
            if args.commands:
                report["commands"] = monitor.commands(airframe["launch"]["start_position"][2])
        except Exception as error:
            monitor.errors.append(str(error))
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGTERM)
                    proc.wait(timeout=10)
            monitor.save(folder)
            node.destroy_node()
            rclpy.try_shutdown()
    report["errors"] = monitor.errors
    data = json.dumps(report, indent=2, allow_nan=False)
    (folder / "flight_check.json").write_text(data + "\n")
    print(data)
    return int(bool(monitor.errors))


if __name__ == "__main__":
    raise SystemExit(main())
