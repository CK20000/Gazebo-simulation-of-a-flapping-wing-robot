#!/usr/bin/env python3
"""Trim an airframe for level flight and write the trims into it (any airframe.json, e.g. from the importer).

    python tools/tune_airframe.py my/airframe.json --speed 8.5            # writes the trims in place (backup .bak)
    python tools/tune_airframe.py my/airframe.json --speed 8.5 --out tuned.json

Steps (stand-alone simulator, full physics):
  1. level-flight trim at --speed with prescribed flapping: pitch attitude, flapping frequency, elevator
  2. those values become the launch attitude, the pitch set point, the elevator trim and the frequency the
     height controller starts from (+8 %)
  3. a 30 s free flight with all controllers; the pitch set point is corrected until the airspeed settles
     at --speed (two corrections at most)
The controller gains themselves are not changed: if the flight oscillates, see docs/bring_your_own_ornithopter.md
("controller gains").
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from mechanism_study import Study, apply_trim, matched_level_flight  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("airframe", type=Path)
    parser.add_argument("--speed", type=float, required=True, help="design flight speed [m/s]")
    parser.add_argument("--out", type=Path, help="write here instead of in place")
    parser.add_argument("--cli", type=Path, default=ROOT / ("build/core/ornithopter_cli.exe" if os.name == "nt" else "build/core/ornithopter_cli"))
    parser.add_argument("--work", type=Path, default=ROOT / "build/tune")
    args = parser.parse_args()
    airframe = json.loads(args.airframe.read_text())
    airframe.setdefault("controller", {}).setdefault("pitch", {})["speed_reference"] = args.speed
    airframe.setdefault("launch", {})["launch_speed"] = args.speed
    study = Study(args.cli.resolve(), args.work.resolve(), args.work.resolve(), "full", args.speed, 1)
    trim = study.trim(airframe)
    print("trim:", trim)
    if "pitch_deg" not in trim:
        print("no level-flight trim found at this speed: try another --speed, check the wing area, the mass and the "
              "drive (stroke, max_frequency)")
        return 1
    tuned = apply_trim(airframe, trim)
    result, tuned = matched_level_flight(study, tuned, trim, airframe.get("name", "airframe"))
    print("free flight (last 10 s):", {k: v for k, v in result.items() if k != "out_dir"})
    target = args.out or args.airframe
    if target == args.airframe:
        shutil.copyfile(args.airframe, args.airframe.with_suffix(".json.bak"))
    target.write_text(json.dumps(tuned, indent=1) + "\n")
    print(f"written {target}")
    return 0 if "crashed" not in result else 2


if __name__ == "__main__":
    raise SystemExit(main())
