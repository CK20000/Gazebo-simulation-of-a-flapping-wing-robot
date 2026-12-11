#!/usr/bin/env python3
"""Syntax-checks the Gazebo wrappers against stub headers (no ROS or Gazebo needed).

    python tools/stub_compile.py [--compiler g++]

Every wrapper source is compiled with `-fsyntax-only` against tools/stubs/<flavour>, the physics
library headers and the wrapper headers.  See tools/stubs/README.md for what this does and does
not prove.  One compiler process at a time.
"""

from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent

JOBS = {
    "classic": {
        "title": "ROS 1 + Gazebo Classic wrappers",
        "includes": ["tools/stubs/classic", "include", "core/include"],
        "sources": [
            "src/lift_drag_plugin.cpp",
            "src/flapping_controller.cpp",
            "src/tail_axis_plugin.cpp",
            "src/pitching_controller.cpp",
            "src/rolling_controller.cpp",
        ],
    },
    "harmonic": {
        "title": "Gazebo Harmonic systems",
        "includes": ["tools/stubs/harmonic", "ros2/include", "core/include"],
        "sources": [
            "ros2/src/lift_drag_system.cpp",
            "ros2/src/flapping_controller_system.cpp",
            "ros2/src/pitching_controller_system.cpp",
            "ros2/src/rolling_controller_system.cpp",
            "ros2/src/chase_camera_system.cpp",
        ],
    },
}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--compiler", default="g++", help="C++17 compiler to use (default: g++)")
    arguments = parser.parse_args()

    failed = 0
    total = 0
    for flavour, job in JOBS.items():
        print(f"== {job['title']} ({flavour}) ==")
        include_flags = []
        for include in job["includes"]:
            include_flags += ["-I", str(REPO_ROOT / include)]
        for source in job["sources"]:
            total += 1
            command = [arguments.compiler, "-std=c++17", "-fsyntax-only", "-Wall", "-Wextra", *include_flags,
                       str(REPO_ROOT / source)]
            completed = subprocess.run(command, capture_output=True, text=True)
            status = "OK" if completed.returncode == 0 else "FAIL"
            warnings = completed.stderr.count("warning:")
            print(f"[{status:>4}] {source}" + (f"  ({warnings} warnings)" if warnings else ""))
            if completed.returncode != 0:
                failed += 1
            if completed.stderr.strip():
                print("\n".join("        " + line for line in completed.stderr.strip().splitlines()[:40]))
    print(f"SUMMARY sources={total} failed={failed}")
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
