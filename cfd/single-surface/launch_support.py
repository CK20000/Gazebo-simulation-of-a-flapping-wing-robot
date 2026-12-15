# SPDX-License-Identifier: Apache-2.0
"""Owner-side launch prerequisites; never starts a solution on import."""
from pathlib import Path
import hashlib
import json
import os
import shutil
import subprocess
import sys
from threading import Thread

from flap import ROOT, GRIDS, SNAPSHOT, sha
from prepare import RANKS, MESHES, CHECK, STATIONS


def verify_inputs():
    report = json.loads(CHECK.read_bytes())
    expected = {station+'-'+level for station in STATIONS for level in GRIDS}
    if set(report)!=expected:
        raise ValueError('Missing mesh quality evidence')
    for name in expected:
        folder = MESHES/name
        evidence = report[name]
        meta = json.loads((folder/'section.json').read_bytes())
        if meta['snapshot_sha256']!=sha(SNAPSHOT):
            raise ValueError('Kinematics or material altered; regenerate both resolutions')
        if not evidence['passed'] or evidence['regions']!=1 or not evidence['min_volume_m3']>0:
            raise ValueError('Invalid checkMesh report for '+name)
        for rel, digest in evidence['files'].items():
            if sha(folder/rel)!=digest:
                raise ValueError('Mesh changed since checkMesh: '+name+' '+rel)
        if (folder/'history').exists() or (folder/'postProcessing').exists():
            raise ValueError('Refusing to mix old intervals with a new campaign')
    if RANKS<2:
        raise RuntimeError('Cannot reserve an MPI decomposition for fewer than two logical processors')
    for tool in ('pimpleFoam','mpirun.openmpi','checkMesh','decomposePar'):
        if not shutil.which(tool):
            raise RuntimeError('Missing launcher dependency: '+tool)
    binary = ROOT/'.local/libsingleSail.so'
    signature = ROOT/'.local/build-id'
    compiled = binary.is_file() and signature.is_file()
    if compiled:
        signed = {}
        for line in signature.read_text().splitlines():
            digest, name = line.split(maxsplit=1)
            signed[name] = digest
        compiled = all(sha(ROOT/name)==signed.get(name) for name in ['singleSail.C','build.sh','sdk.py'])
    if not compiled:
        subprocess.run(['bash','build.sh'],cwd=ROOT,check=True)
    if (ROOT/'reference').is_dir():
        import compare
        compare.inputs(ROOT/'reference')
        if not shutil.which('g++'):
            raise RuntimeError('Missing C++17 compiler for the final reference calculation')
    print('Mesh digests and launch prerequisites verified.',flush=True)


def start_viewer():
    if '--external-viewer' in sys.argv:
        return None
    from monitor import Viewer, ThreadingHTTPServer
    server = ThreadingHTTPServer(('127.0.0.1',0),Viewer)
    Thread(target=server.serve_forever,daemon=True).start()
    print(f'Read-only mesh monitor: http://127.0.0.1:{server.server_port}/',flush=True)
    return server
