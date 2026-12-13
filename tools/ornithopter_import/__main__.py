"""Bring your own ornithopter: model (SDF / URDF + meshes) -> reviewed mapping -> airframe.json + Gazebo model.

    # 1. analyse the model: writes mapping.json, review.html and a first airframe + Gazebo model
    python -m tools.ornithopter_import path/to/model.sdf --out build/import/mybird

    # 2. open build/import/mybird/review.html in a browser, correct what is wrong, download mapping.json

    # 3. build from the corrected mapping
    python -m tools.ornithopter_import path/to/model.sdf --out build/import/mybird --mapping ~/Downloads/mapping.json

    # 4. check it, trim it and fly it
    build/core/ornithopter_cli info --airframe build/import/mybird/gazebo/mybird/airframe.json
    python tools/tune_airframe.py build/import/mybird/gazebo/mybird/airframe.json --speed 8
    build/core/ornithopter_cli fly --airframe build/import/mybird/gazebo/mybird/airframe.json --duration 20

The Gazebo model folder (gazebo/<name>) holds model.sdf with the generic ornithopter system, the meshes and
the airframe.json; docs/bring_your_own_ornithopter.md explains every step.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from .airframe_writer import build_airframe
from .analyze import classify, joint_frame, outlines
from .model_io import load_model
from .review import write_review
from .sdf_writer import write_model

MAPPING_FORMAT = "ornithopter-import-mapping/1"


def make_mapping(model, name: str) -> dict:
    proposal = classify(model)
    return {"format": MAPPING_FORMAT, "name": name, "source": model.source, "reviewed": False,
            "body": proposal["body"], "frame": proposal["frame"], "items": proposal["items"],
            "drive": proposal["drive"], "warnings": list(model.warnings)}


def merge_mapping(proposal: dict, user: dict) -> dict:
    """The user's file wins; links the user's file does not know (model changed) keep the proposal."""
    if user.get("format") != MAPPING_FORMAT:
        raise SystemExit(f"--mapping: not a {MAPPING_FORMAT} file")
    merged = dict(proposal)
    for key in ("name", "body", "frame", "drive", "reviewed"):
        if key in user:
            merged[key] = user[key]
    by_link = {i["link"]: i for i in user.get("items", [])}
    merged["items"] = [dict(item, **{k: by_link[item["link"]][k] for k in ("role", "side", "partner", "drive", "control")
                                     if k in by_link.get(item["link"], {})}) for item in proposal["items"]]
    return merged


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(prog="python -m tools.ornithopter_import", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("model", help="model.sdf or robot.urdf (meshes: STL or OBJ)")
    parser.add_argument("--out", required=True, type=Path, help="output folder")
    parser.add_argument("--mapping", type=Path, help="reviewed mapping.json (from the review page)")
    parser.add_argument("--name", help="airframe / Gazebo model name (default: the model name)")
    parser.add_argument("--search", action="append", default=[], help="extra folder for model:// and package:// URIs")
    parser.add_argument("--analyse-only", action="store_true", help="only mapping.json and review.html")
    args = parser.parse_args(argv)

    model = load_model(args.model, args.search)
    name = (args.name or model.name).replace(" ", "_")
    args.out.mkdir(parents=True, exist_ok=True)
    mapping = make_mapping(model, name)
    if args.mapping:
        mapping = merge_mapping(mapping, json.loads(args.mapping.read_text()))
    (args.out / "mapping.json").write_text(json.dumps(mapping, indent=1) + "\n")
    write_review(args.out / "review.html", mapping, outlines(model, mapping["frame"], mapping["body"]))
    print(f"model {model.name} ({model.format}): {len(model.links)} links, {len(model.joints)} joints")
    for item in mapping["items"]:
        print(f"  {item['link']:24s} {item['role']:9s} {item['side']:6s} partner {item['partner'] or '-':18s} "
              f"confidence {item['confidence']:.2f}")
    print(f"  flight frame: forward {mapping['frame']['forward']}, up {mapping['frame']['up']} "
          f"(confidence {mapping['frame']['confidence']})")
    for warning in mapping["warnings"]:
        print("  warning:", warning)
    print(f"written {args.out / 'mapping.json'} and {args.out / 'review.html'}")
    if args.analyse_only:
        return 0
    airframe, notes = build_airframe(model, mapping)
    frames = {link: joint_frame(model, link) for link in model.links}
    roles = {i["link"]: i["role"] for i in mapping["items"]}
    for link in model.links:
        if roles.get(link) in ("mechanism", "ignore") or link == mapping["body"]:
            frames[link] = model.links[link].pose
    folder = write_model(airframe, args.out / "gazebo", model=model, frames=frames)
    (args.out / "airframe.json").write_text(json.dumps(airframe, indent=1) + "\n")
    for note in notes:
        print("  note:", note)
    print(f"written {args.out / 'airframe.json'} and the Gazebo model {folder}")
    if not mapping.get("reviewed"):
        print("NEXT: open review.html, check the proposal, download mapping.json and run again with --mapping")
    return 0


if __name__ == "__main__":
    sys.exit(main())
