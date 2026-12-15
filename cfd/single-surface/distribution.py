# SPDX-License-Identifier: Apache-2.0
"""Only these inputs are shareable. No prior results, private sources or binaries."""
from pathlib import Path

TOP = [
    "README.md",
    "INPUTS.md",
    "LICENSE",
    "NOTICE",
    "COPYING-GPL-3",
    "sections.png",
    "bird3.json",
    "mesh-check.json",
    "flap.py",
    "mesh.py",
    "prepare.py",
    "controls.py",
    "native.py",
    "campaign.py",
    "compare.py",
    "probe.cpp",
    "model.py",
    "release.py",
    "pairs.py",
    "distribution.py",
    "launch_support.py",
    "singleSail.C",
    "sdk.py",
    "build.sh",
    "foam.sh",
    "monitor.py"
]
PARTS = [
    "0/U",
    "0/p",
    "constant/dynamicMeshDict",
    "constant/transportProperties",
    "constant/turbulenceProperties",
    "constant/polyMesh/points",
    "constant/polyMesh/faces",
    "constant/polyMesh/owner",
    "constant/polyMesh/neighbour",
    "constant/polyMesh/boundary",
    "system/controlDict",
    "system/fvSchemes",
    "system/fvSolution",
    "system/decomposeParDict",
    "section.json"
]


def release_files():
    names = list(TOP)
    for level in ('coarse','medium'):
        for station in ('s05','s09','s11'):
            for leaf in PARTS:
                names.append(f'cases/{station}-{level}/{leaf}')
    return names
