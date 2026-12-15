#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""One MPI case at a time. Adapt at checked native checkpoints, not in mixed epochs."""
from pathlib import Path
import json
import math
import os
import subprocess
import sys
import time
import traceback

import numpy as np

from prepare import (
    ROOT, STOP, MESHES, CHECK, MPI, RANKS, FREQ, PERIOD, MAX_BEATS,
    atomic, event, now, initialize, decompose
)
from native import (
    PROGRESS, positive_times, read_json, settings, solve, valid_checkpoint
)
from pairs import TOL, compare_grids, load_segment, paired_forces

LEVELS = ('coarse', 'medium')
MESH_REPORT = ROOT / 'mesh-comparison.json'
LOCK = ROOT / 'active.lock'


def save(folder, state):
    atomic(folder/'state.json',state)


def blank(folder):
    meta = read_json(folder/'section.json')
    return dict(t=0.0, epoch_s=0.0, epoch=0, cfg=settings(), dt=meta['dt0_s'],
                ceiling=5., pieces=[], repairs=0, consecutive_warnings=0,
                last_pose_error=0., reason='Initial settings', next_test=2,
                changed=False, attempts=0)


def change(folder, state, new, reason, repair=False):
    previous=state['cfg']
    if previous==new and not repair:
        return
    state['epoch']+=1
    state['epoch_s']=state['t']
    state['cfg']=new
    state['changed']=True
    state['reason']=reason
    state['next_test']=int(math.ceil(state['t']*FREQ-1e-8))+2
    state['consecutive_warnings']=0
    event('settings',folder.name,state['t'],previous=previous,current=new,
          reason=reason,epoch=state['epoch'],ceiling=state['ceiling'],
          earliest_valid_pair_end=state['next_test'])


def safer(folder, state, reason, repair):
    cfg=state['cfg']
    co=cfg['maxCo']
    target=max(2.,co-1.0)
    # Once a ceiling is shown to be unsafe, do not oscillate back into it.
    state['ceiling']=min(state['ceiling'],max(2.,co-0.5))
    step_limit=cfg['step_limit']
    if repair or co<=2.0:
        step_limit=min(65536,step_limit*2)
    new=settings(target,min(8,cfg['outer']+1),min(3,cfg['level']+1),step_limit)
    if repair:
        state['dt']=min(state['dt']*0.25,PERIOD/step_limit*0.25)
    change(folder,state,new,reason,repair)


def adjust(folder,state,result,segment):
    cfg=state['cfg']
    final=result['tail']
    if not final:
        return
    monitor=segment/'monitor.jsonl'
    records=[json.loads(x) for x in monitor.read_text().splitlines()] if monitor.exists() else []
    labels=[r['quality'] for r in records[-2:]]+[final['quality']]
    if final['quality']=='unstable' or labels.count('watch')>=2:
        safer(folder,state,'Sustained residual, Co or force roughness warning',False)
        return
    if final['quality']=='watch':
        state['consecutive_warnings']+=1
        if state['consecutive_warnings']>=2:
            safer(folder,state,'Two marginal checkpoint windows',False)
        return
    state['consecutive_warnings']=0
    if 'unstable' in labels:
        return
    if cfg['maxCo'] < state['ceiling']:
        target=min(state['ceiling'],cfg['maxCo']+1.)
        outer=5 if target>=4. else 4
        level=2 if target>=4. else 1
        if state['repairs']:
            outer=max(outer,cfg['outer'])
            level=max(level,cfg['level'])
        new=settings(target,outer,level,cfg['step_limit'])
        change(folder,state,new,'Stable interface correction, fluid residuals and loads; increase target Co')


def quarantine(folder, segment, keep):
    # Preserve, but exclude, every untrusted later time, including partial rank writes.
    for rank in range(RANKS):
        proc=folder/f'processor{rank}'
        for stamp,label in positive_times(proc).items():
            if stamp>keep+1e-10:
                target=segment/'rejected'/proc.name/label
                target.parent.mkdir(parents=True,exist_ok=True)
                (proc/label).rename(target)


def commit(folder,state,tag,end,dt,reason):
    verified=valid_checkpoint(folder,end)
    segment=folder/'history'/tag
    force,info,digest=load_segment(folder,tag,before=end)
    begin=state['t']
    if (len(force)<1 or force[0,0]<=begin or abs(force[-1,0]-end)>1e-10 or
            np.max(np.diff(np.r_[begin,force[:,0]]))>PERIOD/360 or
            not np.all(info[:,8]==state['cfg']['outer'])):
        raise ValueError('Invalid force timeline or PIMPLE iteration count in '+tag)
    state['pieces'].append(dict(tag=tag,begin=begin,end=end,epoch=state['epoch'],
                                settings=state['cfg'],samples=len(force),sha256=digest))
    state.update(t=verified['time_s'],last_pose_error=verified['wall_error_m'],
                 dt=dt,changed=False,reason=reason)
    event('checkpoint_validated',folder.name,end,segment=tag,details=verified,
          samples=len(force),epoch=state['epoch'])


def recover(folder,state,tag,result):
    previous=state['t']
    segment=folder/'history'/tag
    last=previous
    log=segment/'monitor.jsonl'
    history=[json.loads(x) for x in log.read_text().splitlines()] if log.exists() else []
    # Exclude the unstable tail and find the newest checkpoint that was followed by
    # a stable diagnostic sample and has all fields, all ranks and the correct pose.
    cutoff=max([r['last_s'] for r in history if r['quality']=='stable']+[previous])
    for t in sorted(positive_times(folder/'processor0'),reverse=True):
        if t<=previous+1e-10 or t>cutoff+1e-11:
            continue
        try:
            valid_checkpoint(folder,t)
            forces, info, signature=load_segment(folder,tag,before=t)
            if abs(forces[-1,0]-t)>1e-10:
                continue
            commit(folder,state,tag,t,float(info[-1,1]),'Recovered valid checkpoint')
            last=t
            break
        except (OSError, ValueError, AssertionError) as problem:
            event('checkpoint_rejected',folder.name,t,reason=str(problem))
    quarantine(folder,segment,last)
    if last>0:
        valid_checkpoint(folder,last)
    state['repairs']+=1
    event('rollback',folder.name,last,segment=tag,reason=result['reason'],
          stopped_at=result['final_s'],number=state['repairs'])
    if state['repairs']>6:
        raise RuntimeError('More than six corrective restarts; manual review required')
    safer(folder,state,'Restart from latest healthy fields: '+result['reason'],True)
    save(folder,state)


def epochs(folder,state):
    # Do not miss a possible stop while bringing a target up to its safe ceiling.
    current=state['t']*FREQ
    if current>=MAX_BEATS-1e-8:
        raise RuntimeError('Repeatability not established within the 18-beat inspection limit')
    if current<1./128-1e-9:
        goal=1./128
    elif current<1./32-1e-9:
        goal=1./32
    elif current<1./8-1e-9:
        goal=1./8
    elif state['cfg']['maxCo']<state['ceiling'] or state['changed']:
        goal=current+0.25
    else:
        goal=float(state['next_test'])
    goal=min(float(MAX_BEATS),goal,float(state['next_test']))
    if goal<=current+1e-9:
        raise RuntimeError('Non-increasing segment endpoint')
    # Each attempted interval has a native checkpoint at most a quarter beat apart.
    end=goal*PERIOD
    count=max(1,int(math.ceil(4*(goal-current)-1e-8)))
    return end,(end-state['t'])/count


def finish_segment(folder,state,tag,result):
    if not result['success']:
        if result['reason']=='operator stop' or STOP.exists():
            raise InterruptedError('Stopped by local marker')
        log=(folder/'history'/tag/'latest.log').read_text(errors='replace').lower()
        numerical=(result['reason'].startswith(('divergence','non-finite')) or
                   'single_sail_reject' in log or 'sigfpe' in log or 'floating point exception (8)' in log or
                   'sigfpe::sighandler' in log)
        if not numerical:
            raise RuntimeError(f"{folder.name}: {result['reason']}. See history/{tag}.")
        recover(folder,state,tag,result)
        return False
    commit(folder,state,tag,result['final_s'],result['dt'],'Continuation at unchanged settings')
    end_beat=state['t']*FREQ
    if abs(end_beat-state['next_test'])<1e-7:
        if paired_forces(folder,state,state['next_test']):
            save(folder,state)
            event('periodic_stop',folder.name,state['t'],epoch=state['epoch'],
                  final_change_s=state['epoch_s'],verified_controls=state['cfg'])
            return True
        pair_file = folder/'pairs'/f"e{state['epoch']:02d}-b{state['next_test']:02d}.json"
        pair_info = read_json(pair_file)
        if not pair_info['diagnostic']['clean']:
            safer(folder,state,'Pair failed flow/structure tolerances; new comparison epoch',False)
            save(folder,state)
            return False
        state['next_test']+=1
    adjust(folder,state,result,folder/'history'/tag)
    save(folder,state)
    return False


def run_case(section,level):
    folder=MESHES/f'{section}-{level}'
    if not folder.exists() or not CHECK.is_file() or folder.name not in read_json(CHECK):
        initialize(section,level)
    audit = read_json(CHECK).get(folder.name,{})
    if not audit.get('passed') or audit.get('regions')!=1:
        raise RuntimeError('Required serial mesh check not passed')
    if (folder/'accepted.json').exists():
        return folder
    atomic(PROGRESS,dict(stage='partitioning',case=folder.name,utc=now(),ranks=RANKS))
    decompose(folder)
    state=read_json(folder/'state.json') if (folder/'state.json').exists() else blank(folder)
    if state['t']>0:
        valid_checkpoint(folder,state['t'])
    while True:
        if STOP.exists():
            raise InterruptedError('Stopped by local marker')
        endpoint,spacing=epochs(folder,state)
        tag=f"{state['attempts']+1:04d}"
        result=solve(folder,state['cfg'],state['t'],endpoint,state['dt'],spacing,tag,state['reason'])
        state['attempts']+=1
        if finish_segment(folder,state,tag,result):
            return folder


def run_all():
    outcome=dict(protocol='matched-phase two-beat tests',station='s09',thresholds=TOL,
                 comparisons=[],selected=None,ranks=RANKS)
    prior=None
    for label in LEVELS:
        folder=run_case('s09',label)
        if prior is not None:
            comparison=compare_grids(prior,folder)
            outcome['comparisons'].append(comparison)
            if comparison['assessment']['agrees']:
                outcome['selected']=prior.name.split('-')[1]
                atomic(MESH_REPORT,outcome)
                break
            atomic(MESH_REPORT,outcome)
        prior=folder
    if not outcome['selected']:
        raise RuntimeError('No adjacent mesh pair agreed. Retain all grid evidence, no selection.')
    chosen=outcome['selected']
    event('coarsest_agreeing_grid',case='s09',selected=chosen)
    for section in ('s05','s11'):
        run_case(section,chosen)
    atomic(PROGRESS,dict(stage='building reference',utc=now(),grid=chosen))
    source=ROOT/'reference'
    if not source.is_dir():
        event('CFD_complete_without_reference',selected=chosen,
              reason='Add a matching bird3 source for the optional reference analysis')
        atomic(PROGRESS,dict(stage='CFD complete; reference not supplied',utc=now(),grid=chosen))
        return
    subprocess.run([sys.executable,'-B','-u','model.py',str(source)],cwd=ROOT,check=True)
    atomic(PROGRESS,dict(stage='analysing',utc=now(),grid=chosen))
    subprocess.run([sys.executable,'-B','-u','release.py'],cwd=ROOT,check=True)
    atomic(PROGRESS,dict(stage='complete',utc=now(),grid=chosen,ranks=RANKS))
    event('release_complete',selected=chosen)


def main():
    from launch_support import verify_inputs, start_viewer
    os.chdir(ROOT)
    if STOP.exists() or LOCK.exists() or (ROOT/'changes.jsonl').exists():
        raise SystemExit('Existing or stopped study: preserve it; start in a fresh extraction.')
    verify_inputs()
    with LOCK.open('x') as handle:
        print(os.getpid(),file=handle)
    server = None
    try:
        server = start_viewer()
        event('supervisor_start',ranks=RANKS,order=['s09-coarse','s09-medium','s05','s11'],
              agreement=TOL,mpi=MPI)
        run_all()
    except BaseException as problem:
        atomic(ROOT/'error.log',traceback.format_exc())
        event('campaign_stopped',reason=str(problem))
        atomic(PROGRESS,dict(stage='stopped',utc=now(),error=str(problem)))
        raise
    finally:
        if server is not None:
            server.shutdown()
            server.server_close()
        LOCK.unlink(missing_ok=True)


if __name__=='__main__':
    main()
