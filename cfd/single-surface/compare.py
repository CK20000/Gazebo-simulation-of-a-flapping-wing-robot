#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Evaluate the pinned model against the two accepted adaptive CFD beats."""
import argparse
import csv
import io
import json
import math
import os
from pathlib import Path
import re
import subprocess

import numpy as np
from flap import (CYCLES, GRIDS, MOCK_STEPS, ROOT, SNAPSHOT, cases_dir,
                  core_fingerprint, kinematics, motion, put, sha)

D = json.loads(SNAPSHOT.read_bytes())
BUILD = ROOT / '.probe'


def inputs(v4):
    model = v4.resolve() / 'ornithopter-v3'
    air = model / 'airframes/bird3/airframe.json'
    core = model / 'core'
    if sha(air) != D['airframe_sha256'] or core_fingerprint(core) != D['core_sha256']:
        raise ValueError('Simulator changed: do not combine with this snapshot.')
    return air, core


def build(v4):
    """Compile exact pinned upstream files without running upstream build scripts."""
    _, core = inputs(v4)
    BUILD.mkdir(exist_ok=True)
    paths = sorted((core / 'src').glob('*.cpp'))
    sources = [str(p) for p in paths if p.name != 'aero_logic.cpp']
    command = ['g++', '-O1', '-std=c++17', '-DNDEBUG', '-I', str(core / 'include'),
               '-I', str(core / 'src'), str(ROOT / 'probe.cpp'), *sources, '-o', 'probe']
    env = dict(os.environ, TMPDIR=str(BUILD), HOME=str(BUILD))
    subprocess.run(command, cwd=BUILD, env=env, check=True)
    inputs(v4)
    put(BUILD / 'source-id', D['core_sha256'] + ':' + sha(ROOT / 'probe.cpp'))
    print('External probe compiled against matching C++ sources.')


def reference(meta, times, v4):
    air, _ = inputs(v4)
    if (BUILD / 'source-id').read_text() != D['core_sha256'] + ':' + sha(ROOT / 'probe.cpp'):
        raise ValueError('Rebuild the probe first.')
    phase = times * D['frequency_hz']
    beta, rate, accel = motion(D, phase)
    _, dh, ddh, theta, _ = kinematics(D, meta, phase)
    dt = np.r_[times[1]-times[0], np.diff(times)]
    stream = io.StringIO()
    print(D['speed_mps'], math.radians(D['alpha_deg']), math.radians(D['elevator_deg']), file=stream)
    np.savetxt(stream, np.column_stack([times, dt, beta, rate, accel, dh, ddh]), fmt='%.16g')
    run = subprocess.run([str(BUILD / 'probe'), str(air), str(meta['strip_index'])],
                         cwd=BUILD, input=stream.getvalue(), capture_output=True, text=True)
    if run.returncode:
        raise RuntimeError(run.stderr)
    values = np.genfromtxt(io.StringIO(run.stdout), names=True, delimiter=',')
    assert len(values) == len(times)
    result = {k: values[k] for k in values.dtype.names}
    for field, target in [('time_s', times), ('eta', meta['eta']), ('twist_rad', theta),
                          ('chord_m', meta['chord_m'])]:
        np.testing.assert_allclose(result[field], target, atol=2e-10)
    if not np.isfinite(np.column_stack(list(result.values()))).all():
        raise ValueError('Non-finite reference data')
    return result


MODELS = ('plane', 'static', 'uninduced', 'wake')


def harmonic(x):
    return 2 * (np.fft.rfft(x)[1] / len(x))


def score(cfd, model):
    """All signs are CFD minus reference; positive lag means CFD peaks later."""
    a, b = harmonic(cfd), harmonic(model)
    return dict(mean_cfd=float(cfd.mean()), mean_reference=float(model.mean()),
                bias=float(np.mean(cfd - model)), rms_error=float(np.mean((cfd-model)**2)**0.5),
                first_cfd=float(abs(a)), first_reference=float(abs(b)),
                lag_deg=None if min(abs(a), abs(b)) < 0.005 else float(np.degrees(-np.angle(a / b))))


def cyclic_analysis(meta, f, ref):
    frequency = D['frequency_hz']
    tf = f['time_s'] * frequency
    tr = ref['time_s'] * frequency
    if (tf[0] > CYCLES-2+0.01 or tf[-1] < CYCLES-1e-6 or np.diff(tf).max() > 0.005 or
            tr[-1] < CYCLES-1e-6):
        raise ValueError('Missing steps or cycles')
    phase = np.arange(1,361) / 360
    cycles = np.arange(CYCLES-2, CYCLES)[:, None] + phase[None, :]
    table = dict(phase=phase)
    stats = {}
    for col in ('CL', 'CT'):
        samples = np.interp(cycles, tf, f[col + '_cfd'])
        measured = samples.mean(axis=0)
        table[col + '_cfd'] = measured
        table[col + '_cfd_sigma'] = samples.std(axis=0)
        delta = np.diff(samples, axis=0)
        spread = np.sqrt(np.mean(delta**2, axis=1)).max()
        rel = float(spread / max(np.sqrt(np.mean(measured**2)), 0.02))
        stats[col] = {'max_last2_cycle_rms_delta_fraction': rel, 'repeatable_5pct': rel < 0.05}
        for version in MODELS:
            key = col + '_' + version
            table[key] = np.interp(cycles, tr, ref[key]).mean(axis=0)
            stats[col][version] = score(measured, table[key])
    for k in ('sep_plane', 'sep_wake', 'alpha_wake_rad', 'induced_mps', 'twist_rad'):
        table[k] = np.interp(cycles, tr, ref[k]).mean(axis=0)
    solved = (ref['wake_solved'] > 0) & (tr > CYCLES-2+1e-9)
    if not solved.any():
        raise ValueError('No native wake solves in the evaluation window')
    stats['wake_solves'] = int(solved.sum())
    stats['max_rel_wake_residual'] = float(np.max(ref['wake_residual'][solved] / ref['wake_scale'][solved]))
    stats['limited_steps'] = int(np.sum(ref['limited'][solved] > 0))
    stats['interpretation'] = 'Check grid, step, domain and transition before any coefficient change.'
    return stats, table


def write_columns(path, data):
    np.savetxt(path, np.column_stack(list(data.values())), fmt='%.12g', delimiter=',',
               header=','.join(data), comments='')


