#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Motion-aligned, post-adjustment force and grid checks; no model fitting here."""
from pathlib import Path
import hashlib
import math

import numpy as np

from prepare import D, FREQ, PERIOD, ROOT, RANKS, atomic, event
from native import read_json

BINS = 360
PHASE = np.arange(1, BINS + 1) / BINS
KEYS = ('CL_cfd', 'CT_cfd', 'CL_pressure', 'CT_pressure', 'CL_viscous', 'CT_viscous',
        'CL_cloth', 'CT_cloth', 'CL_frame', 'CT_frame',
        'hem_m', 'bow_m', 'skew_m', 'roll_m', 'interface_m')
TOL = dict(normalized_rms=0.05, lift_mean=0.02, thrust_mean=0.01, phase_deg=5.0,
           shape_rms=0.05, shape_floor_m=0.0005, coupling_p95_m=1e-6)


def load_segment(folder, tag, before=None):
    path = folder / 'history' / tag
    meta = read_json(folder / 'section.json')
    def read_component(key):
        files = list(path.glob(f'postProcessing/{key}/*/force.dat'))
        if len(files) != 1:
            raise ValueError(f'Expected one {key} native force file under {path}')
        with files[0].open() as stream:
            data = np.loadtxt((ln.replace('(', ' ').replace(')', ' ') for ln in stream), ndmin=2)
        if before is not None:
            data = data[data[:,0] <= before + 1e-11]
        return data, files[0]

    values, total_path = read_component('foilLoads')
    cloth, cloth_path = read_component('clothLoads')
    frame, frame_path = read_component('frameLoads')
    with (path / 'steps.csv').open() as stream:
        info = np.loadtxt(stream, skiprows=1, delimiter=',', ndmin=2)
    if before is not None:
        info = info[info[:, 0] <= before + 1e-11]
    if info.shape[1] != 22 or not np.isfinite(info).all():
        raise ValueError('Missing or invalid membrane/flow diagnostics')
    if cloth.shape != values.shape or frame.shape != values.shape:
        raise ValueError('Missing cloth or frame force samples')
    np.testing.assert_allclose(cloth[:,0],values[:,0],rtol=0.,atol=1e-12)
    np.testing.assert_allclose(frame[:,0],values[:,0],rtol=0.,atol=1e-12)
    np.testing.assert_allclose(values[:,1:],cloth[:,1:]+frame[:,1:],atol=1e-9,rtol=1e-6)
    if len(values) == 0 or values.shape != (len(info), 10) or not np.isfinite(values).all():
        raise ValueError('Incomplete native force output or mismatched step count')
    if not np.all(np.diff(values[:, 0]) > 0):
        raise ValueError('Non-increasing time in native force history')
    np.testing.assert_allclose(info[:, 0], values[:, 0], rtol=0, atol=1e-12)
    combined, pressure, viscous = values[:, 1:4], values[:, 4:7], values[:, 7:10]
    np.testing.assert_allclose(combined, pressure + viscous, rtol=1e-7, atol=1e-10)
    np.testing.assert_allclose(combined[:, 2], 0, atol=1e-9)
    a = math.radians(meta['alpha_deg'])
    denominator = 0.5*meta['density']*meta['speed_mps']**2*meta['chord_m']*meta['span_m']
    rotation = np.array([[-math.sin(a), -math.cos(a)], [math.cos(a), -math.sin(a)]])/denominator
    data = np.column_stack((values[:, 0], combined[:, :2]@rotation,
                            pressure[:, :2]@rotation, viscous[:, :2]@rotation,
                            cloth[:,1:3]@rotation, frame[:,1:3]@rotation, info[:,11:16]))
    np.testing.assert_allclose(data[:, 1:3], info[:, 9:11], rtol=1e-7, atol=1e-8)
    digest = hashlib.sha256()
    for item in (total_path, cloth_path, frame_path, path/'steps.csv'):
        digest.update(item.read_bytes())
    return data, info, digest.hexdigest()


def rms(values):
    return float(np.sqrt(np.mean(np.square(values))))


def agreement(a, b):
    """Two equally weighted, fixed-clock comparisons; never phase-shift a signal to fit."""
    assert a.shape == b.shape == (BINS, 2)
    differences = {}
    for col, key in enumerate(('CL', 'CT')):
        first, second = a[:, col], b[:, col]
        change = rms(second-first)/max(rms((first+second)/2), 0.02)
        mean = float(np.mean(second-first))
        bound = TOL['lift_mean'] if key == 'CL' else TOL['thrust_mean']
        ha, hb = (2*np.fft.rfft(v)[1]/BINS for v in (first, second))
        lag = float(-np.angle(hb/ha, deg=True)) if min(abs(ha), abs(hb)) > 0.02 else None
        accepted = change<=TOL['normalized_rms'] and abs(mean)<=bound
        if lag is not None:
            accepted = accepted and abs(lag)<=TOL['phase_deg']
        differences[key] = dict(normalized_rms=change, mean_delta=mean, lag_deg=lag,
                                mean_first=float(first.mean()), mean_second=float(second.mean()),
                                agrees=bool(accepted))
    return dict(agrees=all(d['agrees'] for d in differences.values()), channels=differences)


def shape_agreement(first, second):
    """Separate signed modal check, covering slack-like reversals and roll."""
    metrics = {}
    for i, name in enumerate(('hem','bow','skew','roll')):
        a = first[:,i]
        b = second[:,i]
        scale = max(rms(0.5*(a+b)),TOL['shape_floor_m'])
        metrics[name] = rms(b-a)/scale
    return dict(relative_rms=metrics, agrees=max(metrics.values())<=TOL['shape_rms'])


def paired_forces(folder, state, stop_beat):
    # An exact 0-degree boundary belongs to the preceding stroke. Use bins 1..360
    # so not even the first interpolation bracket contains a pre-change sample.
    start = (stop_beat-2) * PERIOD
    stop = stop_beat * PERIOD
    change = state['epoch_s']
    if start + 1e-10 < change:
        raise ValueError('Two complete post-adjustment beats are required')
    chunks = []
    diagnostic = []
    hashes = {}
    for piece in state['pieces']:
        if piece['end'] <= start+1e-11 or piece['begin'] >= stop-1e-11:
            continue
        if piece['epoch'] != state['epoch']:
            raise ValueError('Mixed controls across the comparison window')
        f, info, digest = load_segment(folder, piece['tag'], piece['end'])
        if digest != piece['sha256']:
            raise ValueError('Native force or motion history changed after checkpoint')
        indices = (f[:, 0] > start+1e-11) & (f[:, 0] > change+1e-11) & (f[:, 0] <= stop+1e-11)
        chunks.append(f[indices])
        diagnostic.append(info[indices])
        hashes[piece['tag']] = digest
    if not chunks:
        raise ValueError('Missing post-adjustment forces')
    output = np.vstack(chunks)
    solver = np.vstack(diagnostic)
    target = np.r_[PHASE+stop_beat-2, PHASE+stop_beat-1]
    time_axis = output[:, 0]*FREQ
    dt = np.diff(time_axis)
    if (np.any(dt<=0) or dt.max()>1/BINS or time_axis[0] > target[0] or
            abs(time_axis[-1]-stop_beat)>1e-7):
        raise ValueError('The force clock cannot fully resolve this pair')
    phase_values = np.column_stack([np.interp(target, time_axis, y) for y in output[:, 1:].T])
    if not np.isfinite(phase_values).all() or not np.any(np.abs(phase_values[:, 4:6])>1e-10):
        raise ValueError('Missing force components')
    check = agreement(phase_values[:BINS, :2], phase_values[BINS:, :2])
    shape = shape_agreement(phase_values[:BINS,10:14],phase_values[BINS:,10:14])
    check['shape'] = shape
    check['agrees'] = bool(check['agrees'] and shape['agrees'])
    if np.max(np.ptp(phase_values[:,10:14],axis=0)) < 1e-10:
        raise ValueError('No changing cloth displacement; rigid traces cannot qualify')
    diagnostics = dict(samples=len(time_axis),
                       fsi_p95_m=float(np.quantile(solver[:,15],.95)),
                       fsi_max_m=float(np.max(solver[:,15])),
                       hem_range_mm=(np.ptp(phase_values[:,10])*1000).item(),
                       bow_range_mm=(np.ptp(phase_values[:,11])*1000).item(),
                       max_mesh_co=float(np.max(solver[:,21])), peak_Co=float(solver[:, 2].max()),
                       peak_global=float(np.abs(solver[:, 7]).max()),
                       final_p95=float(np.quantile(solver[:, 3], .95)),
                       final_U95=float(np.quantile(solver[:, 4], .95)),
                       max_dt_beats=float(np.max(dt)), wall_error_m=state['last_pose_error'],
                       first_used_s=float(output[0,0]), last_used_s=float(output[-1,0]),
                       epoch=state['epoch'], last_change_s=change,
                       beats=[stop_beat-1, stop_beat], segment_sha256=hashes, config=state['cfg'])
    diagnostics['clean'] = (diagnostics['fsi_p95_m']<=TOL['coupling_p95_m'] and
                            diagnostics['fsi_max_m']<=5e-6 and
                            diagnostics['peak_global']<=1e-5 and
                            diagnostics['peak_Co']<=1.4*state['cfg']['maxCo'] and
                            diagnostics['final_p95']<=4*state['cfg']['pFinal'] and
                            diagnostics['final_U95']<=4*state['cfg']['UFinal'])
    entry = dict(test=check, diagnostic=diagnostics)
    output_path = folder/'pairs'
    output_path.mkdir(exist_ok=True)
    stem = f"e{state['epoch']:02d}-b{stop_beat:02d}"
    atomic(output_path/(stem+'.json'), entry)
    np.savetxt(output_path/(stem+'.csv'), np.column_stack([target,phase_values]), delimiter=',',
               header='absolute_beat,'+','.join(KEYS), comments='', fmt='%.15g')
    event('beat_comparison', folder.name, stop, beats=diagnostics['beats'],
          final_change_s=change, checks=check, clean=diagnostics['clean'])
    if check['agrees'] and diagnostics['clean']:
        atomic(folder/'accepted.json', dict(stem=stem, **entry))
        return True
    return False


def accepted(folder):
    receipt = read_json(folder/'accepted.json')
    if not receipt['test']['agrees'] or not receipt['diagnostic']['clean']:
        raise ValueError('Missing evidence for repeatability')
    values = np.loadtxt(folder/'pairs'/(receipt['stem']+'.csv'), skiprows=1, delimiter=',')
    assert values.shape == (2*BINS,1+len(KEYS))
    if values[0, 0]*PERIOD<=receipt['diagnostic']['last_change_s']:
        raise ValueError('Contaminated force window')
    return receipt, values


def compare_grids(low, high):
    first, f = accepted(low)
    second, g = accepted(high)
    fmean = f[:, 1:3].reshape(2, BINS, 2).mean(axis=0)
    gmean = g[:, 1:3].reshape(2, BINS, 2).mean(axis=0)
    checks = agreement(fmean, gmean)
    left = f[:,11:15].reshape(2,BINS,4).mean(axis=0)
    right = g[:,11:15].reshape(2,BINS,4).mean(axis=0)
    checks['shape'] = shape_agreement(left,right)
    checks['agrees'] = bool(checks['agrees'] and checks['shape']['agrees'])
    entry = dict(low=low.name, high=high.name, assessment=checks,
                 first=first['diagnostic'], second=second['diagnostic'])
    event('grid_comparison',low.name,first['diagnostic']['last_used_s'],
          next_finer=high.name,result=checks)
    return entry
