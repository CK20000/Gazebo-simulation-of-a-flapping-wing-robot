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
import tempfile
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent

JOBS = {
    "harmonic": {
        "title": "Gazebo Harmonic systems",
        "includes": ["tools/stubs/harmonic", "ros2/include", "core/include"],
        "sources": [
            "ros2/src/ornithopter_system.cpp",
            "ros2/src/chase_camera_system.cpp",
        ],
    },
}


def motion_stubs(overlay: Path) -> None:
    """Declare the Harmonic motion-command APIs missing from the v2 stub fixture.

    The overlay is temporary and is only on the syntax checker's include path.
    No plugin source is substituted. Runtime semantics need a real Harmonic run.
    """
    base = REPO_ROOT / "tools/stubs/harmonic/gz"
    gz = overlay / "gz"
    (gz / "sim/components").mkdir(parents=True)
    (gz / "math").mkdir()
    (gz / "msgs").mkdir()
    (gz / "msgs/stringmsg.pb.h").write_text(
        "#pragma once\n#include <string>\nnamespace gz::msgs { class StringMsg { public: void set_data(const std::string &); }; }\n",
        encoding="utf-8")
    extra = {
        "math/Vector3.hh": "  static const Vector3d Zero;",
        "sim/Link.hh": ("  void SetLinearVelocity(EntityComponentManager &, const math::Vector3d &) const;\n"
                        "  void SetAngularVelocity(EntityComponentManager &, const math::Vector3d &) const;"),
        "sim/EntityComponentManager.hh": "  template<class Component> bool RemoveComponent(Entity);",
    }
    for header, declarations in extra.items():
        text = (base / header).read_text(encoding="utf-8")
        (gz / header).write_text(text.replace("public:\n", "public:\n" + declarations + "\n", 1), encoding="utf-8")
    (gz / "sim/Joint.hh").write_text("""#pragma once
#include <vector>
#include <gz/sim/EntityComponentManager.hh>
namespace gz::sim {
class Joint {
public:
  explicit Joint(Entity);
  void ResetPosition(EntityComponentManager &, const std::vector<double> &);
  void ResetVelocity(EntityComponentManager &, const std::vector<double> &);
};
}
""", encoding="utf-8")
    for name in ("LinearVelocityCmd", "AngularVelocityCmd"):
        (gz / "sim/components" / (name + ".hh")).write_text(
            f"#pragma once\nnamespace gz::sim::components {{ struct {name}; }}\n", encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--compiler", default="g++", help="C++17 compiler to use (default: g++)")
    arguments = parser.parse_args()

    with tempfile.TemporaryDirectory(dir=REPO_ROOT / "results") as tmp:
        motion_stubs(Path(tmp))
        return compile_sources(arguments.compiler, tmp)


def compile_sources(compiler: str, overlay: str) -> int:
    failed = 0
    total = 0
    for flavour, job in JOBS.items():
        print(f"== {job['title']} ({flavour}) ==")
        include_flags = ["-I", overlay]
        for include in job["includes"]:
            include_flags += ["-I", str(REPO_ROOT / include)]
        for source in job["sources"]:
            total += 1
            command = [compiler, "-std=c++17", "-fsyntax-only", "-Wall", "-Wextra", *include_flags,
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
