#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""One synchronous MPI segment under live native-log supervision."""
from collections import deque
from pathlib import Path
import gzip
import json
import math
import os
import re
import signal
import subprocess
import time
import traceback

import numpy as np
from prepare import (ROOT, MESHES, D, STATIONS, RANKS, MPI, PERIOD, FREQ,
                     STOP, event, now, atomic, foam_header)
from flap import kinematics, GRIDS

PROGRESS = ROOT / 'progress.json'
from controls import settings, dictionaries


def read_json(path):
    return json.loads(path.read_bytes())


def read_list(p):
    raw = p.read_text()
    m = re.search(r'\n\s*(\d+)\s*\n\s*\(\s*\n',raw)
    if not m:
        raise ValueError('Missing OpenFOAM list in '+str(p))
    data = raw[m.end():].split('\n)')[0].replace('(', ' ').replace(')', ' ')
    return np.fromstring(data,sep=' ').reshape(int(m[1]),-1)


def positive_times(proc):
    out={}
    for p in proc.iterdir():
        try:
            value=float(p.name)
        except ValueError:
            continue
        if value>0 and p.is_dir():
            out[value]=p.name
    return out


def deformed_points(xy, q, meta, t):
    """Reconstruct the position of the written surfaces; this is not a solve."""
    h, _, _, pitch, _ = kinematics(D, meta, np.array([0.,t*FREQ]))
    c, s = np.cos(pitch[0]), np.sin(pitch[0])
    initial = xy @ np.array([[c,s],[-s,c]])
    x, y = initial.T
    length = meta['run_m']
    join = meta['sleeve_join_m']
    radius = meta['sleeve_radius_m']
    thickness = meta['material']['thickness_m']

    def fade(v):
        r = np.clip(v,0.,1.)
        return 1-r*r*(3-2*r)

    def zbase(x):
        a = np.clip(x/length,0.,1.)
        return meta['spar_radius_m']+4*meta['rise_m']*a*(1-a)

    xi = np.clip((x-join)/(length-join),0.,1.)
    bell = 4*xi*(1-xi)
    dw = np.hypot(np.maximum(0.,np.maximum(-x,x-length)),
                  np.maximum(0.,np.abs(y-zbase(x)-thickness/2)-thickness/2))
    dr = np.maximum(0.,np.hypot(x,y)-radius)
    active = (x>join)&(dr>1.e-10)
    tissue = np.zeros_like(x)
    tissue[active] = dr[active]**2/(dr[active]**2+dw[active]**2*np.exp(-(dr[active]/(3*radius))**2))
    tissue[(dw<1.e-10)&(x>join+1.e-10)] = 1.
    if meta['diagonal_mm']:
        rod = 0.001*meta['diagonal_mm']['center_xi_z_mm'][0]
        dist = np.maximum(0., np.hypot((x-rod)/1.102938335,y)-0.001)
        away = dist**2 / (dist**2+dw**2+1.e-30)
        freer = fade(np.maximum(0.,4*radius-dist)/(4*radius))
        lock = np.asarray(dist>=1.e-10,dtype=float)
    else:
        away = freer = lock = np.ones_like(x)
    up = lock*away*tissue*fade(dw/(0.42*length))
    free = np.column_stack([np.full_like(x,join),zbase(join)+y-zbase(x)])
    free *= ((1.-xi)*fade(dw/(4*radius)))[:,None]
    tube = initial*fade(np.maximum(0.,dr-2*thickness)/(4*radius))[:,None]
    arm = (tube*(1.-tissue[:,None])+free*tissue[:,None])*(lock*freer)[:,None]
    angle = q[3]/radius
    c, s = np.cos(angle), np.sin(angle)
    result = initial + arm @ np.array([[c-1.,s],[-s,c-1.]])
    result[:,1] += up*(xi*q[0]+bell*q[1]+bell*(2*xi-1)*q[2])
    c, s = np.cos(pitch[1]), np.sin(pitch[1])
    return result @ np.array([[c,-s],[s,c]]) + [0.,h[1]-h[0]]


def valid_checkpoint(folder,t):
    times = positive_times(folder/'processor0')
    candidates = [s for s in times if abs(s-t)<1.e-10]
    if len(candidates)!=1:
        raise ValueError('No unique native time directory for requested restart')
    t0 = candidates[0]
    stamp = times[t0]
    meta = read_json(folder/'section.json')
    n = meta['n_boundary']
    initial = read_list(folder/'constant/polyMesh/points')[:n,:2]
    current = np.full_like(initial,np.nan)
    state = None
    for rank in range(RANKS):
        proc = folder/f'processor{rank}'
        checkpoint = proc/stamp
        for key in ('p','U','phi','polyMesh/points'):
            f = checkpoint/key
            if not f.is_file() or f.stat().st_size<100:
                raise ValueError(f'Incomplete checkpoint {f}')
            with f.open('rb') as file:
                file.seek(-90,2)
                if b'***' not in file.read():
                    raise ValueError('No native end marker in '+str(f))
        saved = np.loadtxt(checkpoint/'sailState.dat',ndmin=1)
        if saved.shape!=(10,) or not np.all(np.isfinite(saved)) or abs(saved[0]-t0)>1e-9:
            raise ValueError('Unverified structural restart state')
        if saved[1]<3 or saved[1]>8:
            raise ValueError('Sail did not receive the requested PIMPLE sweeps')
        if state is None:
            state = saved
        elif not np.allclose(saved,state,rtol=1e-9,atol=1e-11):
            raise ValueError('Different structural state on different MPI ranks')
        mapping = read_list(proc/'constant/polyMesh/pointProcAddressing')[:,0].astype(int)
        selected = (mapping>=0)&(mapping<n)
        if selected.any():
            points = read_list(checkpoint/'polyMesh/points')
            current[mapping[selected]] = points[selected,:2]
    if not np.all(np.isfinite(current)):
        raise ValueError('Incomplete reconstructed wall coordinates')
    expected = deformed_points(initial,state[2:6],meta,t0)
    error = float(np.max(np.linalg.norm(current-expected,axis=1)))
    if not np.isfinite(error) or error > 1.e-5*meta['chord_m']:
        raise ValueError(f'Checkpoint moving-wall geometry differs by {error} m')
    return dict(time_s=t0,stamp=stamp,wall_error_m=error,modal_state=state[2:].tolist())


FLOAT = r'[-+0-9.eE]+'
LINEAR = re.compile(r'Solving for (Ux|Uy|p), Initial residual = (\S+), Final residual = (\S+), No Iterations (\d+)')
TOTAL = re.compile(r'^\s*Total\s*:\s*\(\s*(\S+)\s+(\S+)\s+([^\s)]+)')
CONT = re.compile(r'sum local = (\S+), global = (\S+),')


def quantile(values,q):
    return float(np.quantile(np.asarray(values,dtype=float),q))


def force_ready(t):
    # All six prepared 0/U files impose the full freestream from t=0.
    # The moving-wall startup is impulsive. Exclude the initial interval
    # through the first campaign.epochs() checkpoint, not a fixed number
    # of steps or a fresh grace period on each continuation.
    return t * FREQ > 1.0 / 128 + 1.e-9


def force_excursion(row):
    return force_ready(row['t']) and (abs(row['CL']) > 30 or abs(row['CT']) > 30)


def window(rows,cfg):
    # Preserve all rows for fluid, mesh and coupling checks. Never take
    # a force difference across the startup boundary.
    force = np.array([[row['CL'], row['CT']] for row in rows if force_ready(row['t'])])
    peak = increment = curvature = None
    if len(force):
        peak = float(np.abs(force).max())
    if len(force) >= 2:
        increment = quantile(np.linalg.norm(np.diff(force, axis=0), axis=1), .95)
    if len(force) >= 3:
        curvature = quantile(np.linalg.norm(np.diff(force, n=2, axis=0), axis=1), .95)
    metrics=dict(first_s=rows[0]['t'],last_s=rows[-1]['t'],n=len(rows),
                 p95=quantile([a['p'] for a in rows],.95),
                 U95=quantile([a['vel'] for a in rows],.95),
                 Co_peak=max(a['co'] for a in rows),
                 abs_global_peak=max(a['cont'] for a in rows),
                 final_outer_U_initial95=quantile([a['initU'] for a in rows],.95),
                 force_samples=len(force), force_increment95=increment, force_curvature95=curvature,
                 force_peak=peak, p_iterations95=quantile([a['pit'] for a in rows],.95))
    metrics.update(
        fsi95_m=quantile([a['fsi'] for a in rows],.95),
        motion_peak_m=max(a['motion_step'] for a in rows),
        meshCo_peak=max(a['meshCo'] for a in rows),
        bow_peak_mm=1000*max(abs(a['bow_m']) for a in rows),
        hem_peak_mm=1000*max(abs(a['hem_m']) for a in rows)
    )
    bad = (metrics['fsi95_m']>5e-6 or metrics['p95']>4*cfg['pFinal'] or metrics['U95']>4*cfg['UFinal'] or
           metrics['abs_global_peak']>1.e-5 or metrics['Co_peak']>cfg['maxCo']*1.4 or
           metrics['final_outer_U_initial95']>.005 or
           (increment is not None and increment > .25) or
           (curvature is not None and curvature > .16) or
           (peak is not None and peak > 12))
    smooth = (metrics['fsi95_m']<1.e-6 and metrics['p95']<=1.1*cfg['pFinal'] and metrics['U95']<=1.1*cfg['UFinal'] and
              metrics['Co_peak']<=1.16*cfg['maxCo'] and metrics['abs_global_peak']<1.e-6 and
              metrics['final_outer_U_initial95']<.001 and
              (increment is None or increment < .10) and
              (curvature is None or curvature < .06) and
              (peak is None or peak < 8.))
    return dict(metrics,quality='unstable' if bad else 'stable' if smooth else 'watch')


def halt(proc):
    if proc.poll() is not None:
        return
    proc.terminate()
    try:
        proc.wait(timeout=20)
    except subprocess.TimeoutExpired:
        import signal
        os.killpg(proc.pid,signal.SIGKILL)
        proc.wait()


def solve(folder, cfg, begin, target, dt, spacing, tag, reason, continuation=None):
    name=folder.name
    job=folder/'history'/tag
    job.mkdir(parents=True,exist_ok=False)
    if STOP.exists():
        raise InterruptedError('Local STOP set')
    if (folder/'postProcessing').exists():
        raise FileExistsError('Unrecorded force history; refusing to overwrite')
    for key,value in dictionaries(folder,cfg,begin,target,dt,spacing).items():
        atomic(job/key,value)
        atomic(folder/'system'/key,value)
    event('solver_start',name,begin,segment=tag,end_s=target,settings=cfg,start_dt=dt,
          checkpoint_interval=spacing,reason=reason,ranks=RANKS)
    status=dict(case=name,segment=tag,settings=cfg,start_s=begin,end_s=target,stage='starting',ranks=RANKS)
    atomic(PROGRESS,dict(status,utc=now()))
    meta=read_json(folder/'section.json')
    scale=0.5*D['rho_kg_m3']*D['speed_mps']**2*meta['chord_m']*meta['span_m']
    angle=math.radians(D['alpha_deg'])
    ca,sa=math.cos(angle),math.sin(angle)
    steps=0
    t=begin
    co=0.
    peak=0.
    last_dt=dt
    current={}
    carry = continuation or {}
    already = int(carry.get('count', 0))
    requested = False
    trigger = folder / 'bird3StopAtWrite'
    rows = deque(carry.get('rows', ()), maxlen=48)
    tail=deque(maxlen=50)
    samples=list(carry.get('samples', ()))
    bad=int(carry.get('bad', 0))
    why=''
    ended=False
    ranks_seen=0
    executed=False
    step_watch=time.monotonic()
    begin_wall=step_watch
    proc = subprocess.Popen(MPI+['pimpleFoam','-parallel'],cwd=folder,env=dict(os.environ,PWD=str(folder)),
                            stdout=subprocess.PIPE,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,
                            start_new_session=True,text=True,errors='replace')
    try:
        # Carry over the last two assessments for the original post-interval controller.
        if samples:
            with (job/'monitor.jsonl').open('a') as check:
                for score in samples:
                    check.write(json.dumps(dict(score, carried=True))+'\n')
        with gzip.open(job/'solver.log.gz' ,'wt',compresslevel=1) as log, (job/'steps.csv').open('w') as series:
            fields=['t','dt','co','p','vel','initU','pit','cont','outer','CL','CT',
                    'hem_m','bow_m','skew_m','roll_m','fsi','motion_step',
                    'Q_hem','Q_bow','Q_skew','Q_roll','meshCo']
            series.write(','.join(fields)+'\n')
            for line in proc.stdout:
                log.write(line)
                tail.append(line)
                if 'SINGLE_SAIL_REJECT' in line:
                    why='divergence: structural or moving-mesh limit'
                    break
                if line.startswith('nProcs :'):
                    ranks_seen=int(line.split()[-1])
                if 'FOAM FATAL' in line or 'Floating point exception' in line and 'trapping' not in line:
                    why='solver failure'
                if line.startswith('Courant Number mean:'):
                    co=float(line.split()[-1])
                    peak=max(peak,co)
                if line.startswith('deltaT = '):
                    last_dt=float(line.split()[2])
                if line.startswith('Time = '):
                    t=float(line.split()[2])
                    current=dict(t=t,dt=last_dt,co=co,outer=0)
                    values={}
                    in_forces=False
                    executed=False
                if line.strip()=='End':
                    ended=True
                if not current:
                    continue
                if line.startswith('PIMPLE: iteration '):
                    current['outer']=int(line.split()[-1])
                if line.startswith('Mesh Courant Number mean:'):
                    current['meshCo']=float(line.split()[-1])
                if line.startswith('SailFSI '):
                    modal=line.split()
                    if len(modal)!=12:
                        why='unexpected SailFSI record'
                        break
                    current['fsi_sweep']=int(modal[1])
                    for key,value in zip(fields[11:21],modal[2:]):
                        current[key]=float(value)
                match=LINEAR.search(line)
                if match:
                    key,initial,final,iterations=match.groups()
                    values[key]=(float(initial),float(final),int(iterations))
                    if not all(math.isfinite(a) for a in values[key]):
                        why='non-finite residual'
                        break
                match=CONT.search(line)
                if match:
                    current['cont']=abs(float(match[2]))
                if 'Sum of forces' in line:
                    in_forces=True
                match=TOTAL.search(line)
                if match and in_forces:
                    fx,fy=float(match[1]),float(match[2])
                    current['CL']=(-sa*fx+ca*fy)/scale
                    current['CT']=(-ca*fx-sa*fy)/scale
                    in_forces=False
                if line.startswith('ExecutionTime ='):
                    executed=True
                if not executed:
                    continue
                if 'CL' not in current and not line.startswith('Courant Number mean:') and not ended:
                    continue
                if 'p' not in values or 'Ux' not in values or 'Uy' not in values or 'CL' not in current:
                    why='log parser missing residuals or load'
                    break
                if current.get('fsi_sweep')!=cfg['outer'] or 'meshCo' not in current:
                    why='incomplete two-way coupling or missing mesh Courant data'
                    break
                current.update(p=values['p'][1],pit=values['p'][2],vel=max(values['Ux'][1],values['Uy'][1]),
                               initU=max(values['Ux'][0],values['Uy'][0]))
                if not all(math.isfinite(current[k]) for k in fields):
                    why='non-finite solver data'
                    break
                steps+=1
                clock_step = steps + already
                series.write(','.join(str(current[k]) for k in fields)+'\n')
                if clock_step>10:
                    rows.append(current)
                if clock_step>10 and (current['fsi']>5.e-5 or co>2.5*cfg['maxCo'] or current['cont']>5.e-4 or
                                  force_excursion(current) or current['vel']>.05 or
                                  current['p']>.10 or last_dt<1.e-11):
                    why='divergence: Co, continuity, force, timestep or linear solver excursion'
                    break
                if clock_step%24==0 and len(rows)>=14:
                    scores=window(list(rows),cfg)
                    samples.append(scores)
                    with (job/'monitor.jsonl').open('a') as check:
                        check.write(json.dumps(dict(scores,utc=now()))+'\n')
                    bad=bad+1 if scores['quality']=='unstable' else 0
                    if bad>=2:
                        why='divergence: consecutive unstable windows'
                        break
                if steps==1 or clock_step%24==0 or time.monotonic()-step_watch>15:
                    status.update(stage='solving',steps=steps,beat=t*FREQ,time_s=t,Co=co,
                                  dt=last_dt,latest=samples[-1] if samples else None,
                                  hem_mm=current['hem_m']*1000,bow_mm=current['bow_m']*1000,
                                  fsi_um=current['fsi']*1.e6,meshCo=current['meshCo'])
                    atomic(PROGRESS,dict(status,utc=now()))
                    atomic(job/'latest.log',''.join(tail))
                    series.flush()
                    log.flush()
                    step_watch=time.monotonic()
                if not requested and STOP.exists():
                    if continuation is None:
                        why='operator stop'
                        break
                    # Do not break the log pipe. Let the solver itself complete
                    # the next step, write all ranks and the sail, then emit End.
                    atomic(trigger, 'action=writeNow\n')
                    requested = True
                    event('pause_requested', name, t, segment=tag, action_type='writeNow')
                current={}
    except BaseException:
        atomic(job/'exception.log',traceback.format_exc())
        why='supervisor exception'
    finally:
        if why:
            halt(proc)
        else:
            proc.wait()
        atomic(job/'latest.log',''.join(tail))
        if (folder/'postProcessing').exists():
            (folder/'postProcessing').rename(job/'postProcessing')
    paused = bool(requested and t < target - 1.e-10)
    if not why and (proc.returncode or not ended or (not paused and abs(t-target)>1.e-10) or ranks_seen!=RANKS):
        why='incomplete MPI result'
    stats=window(list(rows),cfg) if len(rows)>5 else None
    done=dict(case=name,settings=cfg,start_s=begin,target=target,final_s=t,dt=last_dt,steps=steps,
              elapsed_s=time.monotonic()-begin_wall,reason=why,success=not why,
              exit=proc.returncode,ranks_seen=ranks_seen,peak_Co=peak,tail=stats,utc=now())
    if continuation is not None and not why:
        done['operator_pause'] = paused
        continuation.update(count=already + steps, rows=list(rows), samples=samples[-2:], bad=bad)
    atomic(job/'summary.json',done)
    event('segment_end',name,t,segment=tag,steps=steps,success=not why,reason=why,tail=stats)
    atomic(PROGRESS,dict(status,steps=steps,beat=t*FREQ,time_s=t,utc=now(),stage='checkpoint' if not why else 'stopped',reason=why))
    return done
