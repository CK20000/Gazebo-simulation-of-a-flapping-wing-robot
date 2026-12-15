#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Record prescribed bird3 sectional histories without changing the simulator."""
import argparse
from pathlib import Path
import json
import numpy as np
import compare
from flap import CYCLES, ROOT, SNAPSHOT, sha, put


def make(source):
    compare.inputs(source)
    stamp = compare.D['core_sha256'] + ':' + sha(ROOT / 'probe.cpp')
    build_id = compare.BUILD / 'source-id'
    if (not (compare.BUILD / 'probe').is_file() or not build_id.is_file() or
            build_id.read_text() != stamp):
        compare.build(source)
    destination = ROOT / 'model'
    destination.mkdir(exist_ok=True)
    evidence = dict(snapshot=sha(SNAPSHOT), core=compare.D['core_sha256'],
                    adapter=sha(ROOT/'probe.cpp'), files={})
    for s in compare.D['sections']:
        print('Native model for', s['name'], flush=True)
        for points in (152, 304):
            t = np.linspace(0.0, CYCLES/compare.D['frequency_hz'], points*CYCLES+1)
            observed = compare.reference(s,t,source)
            partial = destination/(s['name']+'-'+str(points)+'.writing')
            final = partial.with_suffix('.csv')
            compare.write_columns(partial,observed)
            partial.replace(final)
            evidence['files'][final.name] = sha(final)
    compare.inputs(source)
    put(destination/'index.json',json.dumps(evidence,indent=2)+'\n')
    print('Verified native strip force sums and kinematics for all sections.')


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('source',type=Path)
    args = cli.parse_args()
    make(args.source)
