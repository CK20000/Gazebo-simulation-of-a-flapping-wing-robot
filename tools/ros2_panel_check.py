#!/usr/bin/env python3
"""Live flight lab check, run once per airframe after building with ORNITHOPTER_PANEL_TESTS=ON.

The installed launch file starts the real panel, bridge and Gazebo server. A QtTest client
linked with the very same window/transport operates the widgets. A separate rclpy node
checks commands on the wire, including the combined stick axes and exactly one launch.
The check uses an isolated Gazebo partition and local ROS domain; no desktop input.
"""
import argparse
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from geometry_msgs.msg import Vector3
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool, Float32, String


def stop_owned_process(process):
    if process is None or process.poll() is not None:
        return
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=15)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=8)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", default="bird3")
    parser.add_argument("--model-path", type=Path)
    parser.add_argument("--world", default="simple")
    parser.add_argument("--checker", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--domain", type=int, default=79)
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    binary = args.checker.resolve()
    if not binary.is_file():
        parser.error("Build the checker with -DORNITHOPTER_PANEL_TESTS=ON first")
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), GZ_PARTITION=f"flight_lab_{os.getpid()}",
                      ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", QT_QPA_PLATFORM="offscreen",
                      ROS_LOG_DIR=str(out / "ros_logs"), TMPDIR=str(out))
    launch_cmd = ["ros2", "launch", "ornithopter_sim", "ornithopter.launch.py", "gui:=false", "panel:=true",
                  f"model:={args.model}", f"world:={args.world}"]
    qt_cmd = [str(binary), "--ros-args", "-p", f"model:={args.model}"]
    if args.model_path:
        launch_cmd.append(f"model_path:={args.model_path.resolve()}")
        qt_cmd.extend(["-p", f"model_path:={args.model_path.resolve()}"])
    commands = {"start": [], "frequency": [], "height_setpoint": [], "height_hold": [], "sticks": []}
    ns = f"/{args.model}/"
    stats = {"model": args.model, "world": args.world, "wingbeats": 0, "clock_s": 0, "live_topics": 0}
    errors = []
    rclpy.init()
    probe = rclpy.create_node("flight_lab_wire_check")
    start_reader = None
    for key, kind in (("start", Bool), ("frequency", Float32), ("height_setpoint", Float32), ("height_hold", Bool)):
        reader = probe.create_subscription(kind, ns + key, lambda msg, k=key: commands[k].append(msg.data), 32)
        if key == "start":
            start_reader = reader
    probe.create_subscription(Vector3, ns + "sticks", lambda m: commands["sticks"].append([m.x, m.y, m.z]), 32)

    def beat(msg):
        row = json.loads(msg.data)
        if row["frequency_hz"] > 0 and row["time_s"] > 0:
            stats["wingbeats"] += 1

    last_tick = None
    stats["clock_pause_s"] = 0.0

    def clock(msg):
        nonlocal last_tick
        value = msg.clock.sec + msg.clock.nanosec / 1e9
        if value > stats["clock_s"]:
            now = time.monotonic()
            if last_tick is not None and commands["start"]:
                stats["clock_pause_s"] = max(stats["clock_pause_s"], round(now - last_tick, 3))
            last_tick = now
        stats["clock_s"] = value

    probe.create_subscription(String, ns + "telemetry/wingbeat", beat, 32)
    probe.create_subscription(Clock, "/clock", clock, qos_profile_sensor_data)
    session = None
    check = None
    begun = time.monotonic()
    try:
        with (out / "launch.log").open("w") as launch_log, (out / "qt.log").open("w") as test_log:
            session = subprocess.Popen(launch_cmd, cwd=out, start_new_session=True,
                                       stdout=launch_log, stderr=subprocess.STDOUT)
            while stats["live_topics"] < 19 or stats["clock_s"] < 1:
                if session.poll() is not None or time.monotonic() - begun > 55:
                    raise RuntimeError("Installed Qt panel or Gazebo not ready; inspect launch.log")
                rclpy.spin_once(probe, timeout_sec=0.05)
                if "ornithopter_panel" in probe.get_node_names():
                    topics = probe.get_subscriber_names_and_types_by_node("ornithopter_panel", "/")
                    stats["live_topics"] = sum(key.startswith(ns + "telemetry/") for key, _ in topics)
            ready = out / f"start_reader_{os.getpid()}.ready"
            check = subprocess.Popen(qt_cmd, cwd=out, start_new_session=True,
                                     env=dict(os.environ, PANEL_PROBE_READY=str(ready)),
                                     stdout=test_log, stderr=subprocess.STDOUT)
            while check.poll() is None:
                # One installed panel + one QtTest panel. Do not miss the single launch
                # while DDS is still discovering the latter's event publisher.
                if start_reader.get_publisher_count() >= 2 and not ready.exists():
                    ready.touch()
                if session.poll() is not None or time.monotonic() - begun > 170:
                    raise RuntimeError("Qt exercise timeout or server exited")
                rclpy.spin_once(probe, timeout_sec=0.05)
            ready.unlink(missing_ok=True)
            if check.returncode:
                raise RuntimeError(f"Qt exercise exited {check.returncode}; inspect qt.log")
            if "ornithopter_panel" not in probe.get_node_names():
                errors.append("installed panel quit unexpectedly")
            if commands["start"] != [True]:
                errors.append("launch must be sent exactly once")
            if True not in commands["height_hold"] or False not in commands["height_hold"]:
                errors.append("missing height hold transitions")
            if not commands["height_setpoint"] or not commands["frequency"] or commands["frequency"][-1] != 0:
                errors.append("height / frequency / motor-off command missing")
            sticks = commands["sticks"]
            if [1.0, 1.0, 1.0] not in sticks or sticks[-1] != [0.0, 0.0, 0.0]:
                errors.append("simultaneous roll, pitch, yaw or neutral release missing")
            if stats["clock_pause_s"] < 1.0:
                errors.append("no Gazebo /clock pause during the 1.4 s pause test")
            if not stats["wingbeats"]:
                errors.append("no completed wingbeats")
            logs = sorted(out.glob("*_log_*.csv"), key=lambda path: path.stat().st_mtime)
            if not logs:
                errors.append("no CSV recorder output")
            else:
                with logs[-1].open(newline="") as source:
                    rows = list(csv.reader(source))
                stats["recorded_samples"] = len(rows) - 1
                times = [float(row[0]) for row in rows[1:]]
                if len(times) < 20 or any(b <= a for a, b in zip(times, times[1:])):
                    errors.append("insufficient or nonmonotonic simulation timestamps")
                if any(len(row) != len(rows[0]) for row in rows):
                    errors.append("recorder CSV column mismatch")
    except Exception as error:
        errors.append(str(error))
    finally:
        stop_owned_process(check)
        stop_owned_process(session)
        probe.destroy_node()
        rclpy.try_shutdown()
    stats.update(errors=errors, commands=commands)
    (out / "result.json").write_text(json.dumps(stats, indent=2) + "\n")
    print((out / "qt.log").read_text()[-1050:])
    print(f"{args.model} / {args.world}: {stats['live_topics']} topics, {stats['wingbeats']} cycles, "
          f"{stats.get('recorded_samples', 0)} samples, errors={errors}")
    return int(bool(errors))


if __name__ == "__main__":
    raise SystemExit(main())
