#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Phase-resolved bird3 force comparison. Never changes inputs in the simulator."""
from pathlib import Path
import argparse
import hashlib
import itertools
import json
import math
import os
import traceback
from zipfile import ZipFile, ZIP_DEFLATED

import numpy as np
import compare
from flap import ROOT, CYCLES, SNAPSHOT, put, sha

D = compare.D
BATCH = ROOT / 'cases'
DATA = ROOT / 'observations'
MODEL = ROOT / 'model'
REPORT = ROOT / 'results'
STATIONS = tuple(s['name'] for s in D['sections'])
TRIALS = tuple(f'T{i}_{scale}' for i in (1, 2) for scale in (80, 90, 110, 120))
TARGETS = CYCLES - 2 + np.arange(1,721)/360
GRID = TARGETS.reshape(2,360)
BASE = {'T1':3.0, 'T2':1.5}
PARAM = {'T1':'separation_delay','T2':'rate_delay'}


def require(test, message):
    if not test:
        raise ValueError(message)


def json_file(p, data):
    text = json.dumps(data,indent=2,allow_nan=False)+'\n'
    temp = p.with_suffix('.part')
    put(temp,text)
    temp.replace(p)


def load_csv(path):
    rows = np.genfromtxt(path,delimiter=',',names=True)
    required = rows.dtype.names
    require(len(rows)>1 and all(np.all(np.isfinite(rows[k])) for k in required),
            'Invalid or truncated table: '+path.name)
    return {k:rows[k] for k in required}


def ingest():
    from pairs import accepted, agreement, shape_agreement, KEYS, TOL
    mesh = json.loads((ROOT/'mesh-comparison.json').read_bytes())
    chosen = mesh['selected']
    require(chosen is not None and mesh['comparisons'][-1]['assessment']['agrees'],
            'No mesh agreement; no CFD-based fit')
    DATA.mkdir(exist_ok=True)
    audit = {}
    for item in mesh['comparisons']:
        for case in [item['low'],item['high']]:
            receipt, values = accepted(BATCH/case)
            target = DATA/(case+'-study.csv')
            np.savetxt(target,values,delimiter=',',header='absolute_beat,'+','.join(KEYS),
                       comments='',fmt='%.15g')
    for name in STATIONS:
        folder = BATCH / (name+'-'+chosen)
        meta = json.loads((folder/'section.json').read_bytes())
        require(meta['snapshot_sha256']==sha(SNAPSHOT),'Motion fingerprint mismatch')
        receipt, values = accepted(folder)
        check = receipt['diagnostic']
        require(check['first_used_s']>check['last_change_s'],'Use only new-epoch samples')
        base = check['beats'][0]-1
        np.testing.assert_allclose(values[:,0]-base, TARGETS-(CYCLES-2), atol=1e-8,rtol=0)
        match = agreement(values[:360,1:3],values[360:,1:3])
        shape = shape_agreement(values[:360,11:15],values[360:,11:15])
        require(match['agrees'] and shape['agrees'],'Saved force or sail pair no longer agrees')
        require(check['fsi_p95_m']<=TOL['coupling_p95_m'],'Unresolved sail motion')
        columns = dict(
            time_s=TARGETS/D['frequency_hz'],beat=TARGETS,source_beat=values[:,0],
            source_time_s=values[:,0]/D['frequency_hz'], CL_cfd=values[:,1],CT_cfd=values[:,2],
            CL_pressure=values[:,3],CT_pressure=values[:,4], CL_viscous=values[:,5],CT_viscous=values[:,6]
        )
        for column, channel in enumerate(KEYS,1):
            columns[channel] = values[:,column]
        target = DATA/(name+'.csv')
        compare.write_columns(target,columns)
        audit[name] = dict(check,phase_sha256=sha(target),grid=chosen,repeatability=match)
    json_file(DATA/'index.json',dict(snapshot=sha(SNAPSHOT),stations=audit,
                                     solver='OpenCFD pimpleFoam 2412 / adaptive MPI',
                                     mesh=mesh,agreement=TOL))


def screening_text(index):
    mesh = index['mesh']
    rows = [
        '## Mesh study and uncontaminated comparison windows','',
        'The middle section was tested first on successively finer meshes. The selected grid is '
        f"**{mesh['selected']}**. A force comparison is a joint grid and adaptive-time check, not "
        'an asymptotic convergence proof. Each mesh can have a different stable time step.', '',
        '| Section s09 mesh pair | CL normalized RMS change | CT normalized RMS change | '
        'Mean CL change | Mean CT change | Agreement |',
        '|---|---:|---:|---:|---:|---|'
    ]
    for pair in mesh['comparisons']:
        channels = pair['assessment']['channels']
        lift = channels['CL']
        thrust = channels['CT']
        rows.append(f"| {pair['low']} → {pair['high']} | {lift['normalized_rms']:.2%} | "
                    f"{thrust['normalized_rms']:.2%} | {lift['mean_delta']:+.5f} | "
                    f"{thrust['mean_delta']:+.5f} | {'yes' if pair['assessment']['agrees'] else 'no'} |")
    rows += ['',
             '| Station | Last control change, s | First native sample used, s | Accepted beats | '
             'Final Co target | PIMPLE outer iterations |',
             '|---|---:|---:|---:|---:|---:|']
    for name, a in index['stations'].items():
        pair=a['beats']
        rows.append(f"| {name} | {a['last_change_s']:.8f} | {a['first_used_s']:.8f} | "
                    f"{pair[0]} and {pair[1]} | {a['config']['maxCo']:.2f} | {a['config']['outer']} |")
    rows += ['', 'Every data point in the two comparison beats uses the same final numerical '
             'settings. The source time and beat columns preserve the actual CFD clock. The common '
             'phase clock labels the two accepted beats as model periods 5 and 6 without shifting '
             'the forces to minimize error. Beats need not have the same absolute numbers between stations.', '']
    return '\n'.join(rows)


def phase_mean(series,k):
    return np.interp(GRID,series['time_s']*D['frequency_hz'],series[k]).mean(axis=0)


def rms(x):
    return float(np.sqrt(np.mean(x*x)))


def loss(table,variant):
    errors = {}
    for c in ('CL','CT'):
        measured = table[c+'_cfd']
        errors[c]=rms(measured-table[c+'_'+variant])/max(rms(measured),0.02)
    errors['combined']=math.hypot(errors['CL'],errors['CT'])/math.sqrt(2.)
    return errors


def evaluate(name,audit,model_index):
    meta = json.loads((BATCH/(name+'-'+audit['grid'])/'section.json').read_bytes())
    file = DATA/(name+'.csv')
    require(sha(file)==audit['phase_sha256'],'Observation digest mismatch')
    f = load_csv(file)
    np.testing.assert_allclose(f['beat'],TARGETS,atol=1e-10,rtol=0)
    np.testing.assert_allclose(f['beat'],D['frequency_hz']*f['time_s'],atol=1e-10,rtol=0)
    for c in ('CL','CT'):
        np.testing.assert_allclose(f[c+'_cfd'],f[c+'_pressure']+f[c+'_viscous'],rtol=2e-7,atol=1e-8)
    references = []
    for cadence in (152,304):
        modelpath = MODEL / f'{name}-{cadence}.csv'
        require(sha(modelpath)==model_index['files'][modelpath.name], 'Reference changed')
        ref = load_csv(modelpath)
        np.testing.assert_allclose(ref['time_s']*D['frequency_hz'], np.arange(CYCLES*cadence+1)/cadence,
                                   atol=1e-9,rtol=0.)
        np.testing.assert_allclose(ref['chord_m'],meta['chord_m'],atol=1e-9)
        np.testing.assert_allclose(ref['eta'],meta['eta'],atol=1e-9)
        references.append(ref)
    ref, finer = references
    stats, table = compare.cyclic_analysis(meta,f,ref)
    stats['force_scale_N_per_m'] = 0.5 * D['rho_kg_m3'] * D['speed_mps']**2 * meta['chord_m']
    for c in ('CL','CT'):
        for part in ('pressure','viscous','cloth','frame'):
            table[c+'_'+part] = phase_mean(f,c+'_'+part)
        fine_plane = phase_mean(finer,c+'_plane')
        table[c+'_plane_304'] = fine_plane
        table[c+'_wake_304'] = phase_mean(finer,c+'_wake')
        norm = max(rms(table[c+'_cfd']),0.02)
        stats[c]['cadence_effect'] = rms(table[c+'_plane']-fine_plane)/norm
        stats[c]['induction_rms'] = rms(table[c+'_wake']-table[c+'_uninduced'])
        stats[c]['stall_memory_rms'] = rms(table[c+'_plane']-table[c+'_static'])
        for tag in TRIALS:
            table[c+'_'+tag] = phase_mean(ref,c+'_'+tag)
            table[c+'_'+tag+'_304'] = phase_mean(finer,c+'_'+tag)
    for coord in ('hem_m','bow_m','skew_m','roll_m','interface_m'):
        table[coord] = phase_mean(f,coord)
    for channel in ('CL','CT'):
        np.testing.assert_allclose(f[channel+'_cfd'], f[channel+'_cloth']+f[channel+'_frame'],
                                   atol=1.e-8, rtol=1.e-6)
    table['alpha_plane_rad'] = phase_mean(ref,'alpha_plane_rad')
    stats['trial_errors'] = {tag:loss(table,tag) for tag in ('plane',)+TRIALS}
    stats['fine_trial_errors'] = {tag:loss(table,tag+'_304') for tag in ('plane',)+TRIALS}
    stats['max_separation'] = float(np.max(table['sep_plane']))
    stats['separation_swing'] = float(np.ptp(table['sep_plane']))
    stats['audit'] = audit
    stats['chord_m'] = meta['chord_m']
    stats['Re'] = meta['Re']
    stats['max_gamma_discrepancy'] = float(np.max(ref['applied_gamma_error'][ref['time_s']*D['frequency_hz']>4+1e-9]))
    return stats,table


def choose(all_stats):
    # Freeze the training choice on s09 before looking at the two held-out strips.
    fit = all_stats['s09']['trial_errors']
    best = min(TRIALS,key=lambda k:fit[k]['combined'])
    kind, factor = best.split('_')
    screen = dict(parameter=PARAM[kind],current=BASE[kind],test=BASE[kind]*int(factor)/100,
                  key=best,training='s09',held_out=['s05','s11'],gains={},failures=[])
    failed = screen['failures']
    for name, section in all_stats.items():
        if not section['audit']['clean']:
            failed.append(f'{name}: Courant or continuity warning')
        for c in ('CL','CT'):
            if not section[c]['repeatable_5pct']:
                failed.append(f'{name}: successive-cycle {c} RMS change reaches 5%')
            if section[c]['cadence_effect']>0.05:
                failed.append(f'{name}: native {c} cadence effect exceeds 5% of CFD RMS')
        if name=='s09' and section['separation_swing']<0.1:
            failed.append('s09: insufficient dynamic-stall excitation')
        improvement = []
        for key,cadence in (('trial_errors',152), ('fine_trial_errors',304)):
            before = section[key]['plane']
            after = section[key][best]
            gain = (before['combined']-after['combined'])/max(before['combined'],1e-10)
            improvement.append(gain)
            if gain<(0.10 if name=='s09' else 0.03):
                failed.append(f'{name} at {cadence} steps/beat: insufficient error reduction')
            if any(after[c]>1.02*before[c]+1e-7 for c in ('CL','CT')):
                failed.append(f'{name} at {cadence} steps/beat: one channel worsens by more than 2%')
        screen['gains'][name] = improvement
    screen['decision'] = 'hold' if failed else 'test_only'
    return screen


def summary_text(all_stats,screen,items):
    test = f"{screen['parameter']} from {screen['current']:g} to {screen['test']:g} chord transit times"
    if screen['decision']=='test_only':
        verdict = ('**Test '+test+' in a separate validation study.** This is a provisional '
                   '2-D candidate, not an approved change to the flight model.')
    else:
        verdict = ('**Keep the existing simulator coefficients.** The selected isolated-section '
                   'trial did not clear the evidence requirements below.')
    lines = [
        '# Bird3 · single-surface MPI section comparison', '', verdict, '',
        'This report uses two complete post-adjustment periods on the selected mesh for each '
        'station. We compare the native histories in 360 matched phase bins. Positive lift '
        'is up and positive thrust is forward. These are model comparisons, not flight measurements.', '',
        '## Section forces and repeatability', '',
        'Mean forces are per metre of span. Repeatability is the maximum change between adjacent '
        'two accepted waveforms divided by the RMS of the mean waveform (floor 0.02).', '',
        '| Section | Re | Native samples | Mean lift, N/m | Mean thrust, N/m | Lift change | Thrust change | Max Co |',
        '|---|---:|---:|---:|---:|---:|---:|---:|']
    for name,s in all_stats.items():
        cl = s['CL']
        ct = s['CT']
        scale = s['force_scale_N_per_m']
        lines.append(f"| {name} | {s['Re']:,.0f} | {s['audit']['samples']:,} | "
                     f"{scale*cl['plane']['mean_cfd']:+.4f} | {scale*ct['plane']['mean_cfd']:+.4f} | "
                     f"{cl['max_last2_cycle_rms_delta_fraction']:.2%} | "
                     f"{ct['max_last2_cycle_rms_delta_fraction']:.2%} | {s['audit']['peak_Co']:.3f} |")
    lines += ['', '![Cycle-resolved coefficients](results/forces.png)', '',
              '## Force coefficients', '',
              'Bias is CFD minus the named reference. A positive first-harmonic lag means CFD peaks later. '
              'A dash denotes a first harmonic too small to assign phase reliably.', '',
              '| Section | Channel | Reference | CFD mean | Model mean | Bias | Phase RMSE | First harmonic lag |',
              '|---|---|---|---:|---:|---:|---:|---:|']
    for name,s in all_stats.items():
        for channel in ('CL','CT'):
            for model in ('wake','uninduced','plane','static'):
                x = s[channel][model]
                phase = '—' if x['lag_deg'] is None else f"{x['lag_deg']:+.1f}°"
                lines.append(f"| {name} | {channel} | {model} | {x['mean_cfd']:+.5f} | "
                             f"{x['mean_reference']:+.5f} | {x['bias']:+.5f} | {x['rms_error']:.5f} | {phase} |")
    lines += ['', '## How much the model terms contribute', '',
              'Induction is the RMS change from native uninduced to wake-coupled force on the same '
              'three-dimensional motion; this includes feedback on stall. Stall memory is the planar '
              'dynamic–static difference. Neither contrast is a measured CFD decomposition.', '',
              '| Section | Induction RMS CL / CT | Stall memory RMS CL / CT | Separation swing | Limited solves / solves | Max relative wake residual |',
              '|---|---:|---:|---:|---:|---:|']
    for name,s in all_stats.items():
        cl = s['CL']
        ct = s['CT']
        lines.append(f"| {name} | {cl['induction_rms']:.4f} / {ct['induction_rms']:.4f} | "
                     f"{cl['stall_memory_rms']:.4f} / {ct['stall_memory_rms']:.4f} | "
                     f"{s['separation_swing']:.3f} | {s['limited_steps']} / {s['wake_solves']} | "
                     f"{s['max_rel_wake_residual']:.3g} |")
    if any(s['limited_steps'] or s['max_rel_wake_residual']>1e-5 for s in all_stats.values()):
        lines += ['', '**Wake diagnostic:** capping or a large wake residual was present. Inspect the '
                  'underlying circulation solve separately before interpreting these differences.']
    lines += ['', '## Dynamic-stall trial', '',
              'Best one-at-a-time trial on s09: **'+test+'**. Positive gain is a smaller error. '
              'A ranking is not by itself a recommendation. The other two sections did not select the trial.', '',
              '| Station | Role | Base score | Trial score | Improvement at 152 / 304 steps per beat |',
              '|---|---|---:|---:|---:|']
    for name,s in all_stats.items():
        gains = screen['gains'][name]
        role = 'training' if name=='s09' else 'held out'
        base = s['trial_errors']['plane']['combined']
        changed = s['trial_errors'][screen['key']]['combined']
        lines.append(f'| {name} | {role} | {base:.5f} | {changed:.5f} | {gains[0]:+.2%} / {gains[1]:+.2%} |')
    lines += ['', 'Score: RMS of the lift and thrust waveform RMSEs, each divided by '
              'its CFD waveform RMS with a floor of 0.02. Only one lag varies per trial, by 10% '
              'or 20% in either direction. Static polar, filter and added mass remain fixed. '
              'Both reference cadences must improve by at least 10% at s09 and 3% at each '
              'held-out station, with no channel worsening by more than 2%. We also require '
              'less than 5% adjacent-cycle change, no material time resolution warning, '
              'acceptable solver diagnostics and a training separation swing of at least 0.10.', '']
    if screen['failures']:
        lines += ['Reasons to withhold a change:', ''] + ['- '+message for message in screen['failures']]
    else:
        lines += ['The trial passed this screening rule, not independent experimental validation.']
    lines += ['', '**Wake:** hold `wake_core_chord_fraction = 0.30` and `max_induced_speed = 3 m/s`. '
              'An isolated 2-D section cannot determine a tip vortex, the three-dimensional induction '
              'distribution, or a velocity cap. Validate those with finite-wing data. Do not tune '
              'Newton iterations as an aerodynamic coefficient.', '',
              '**Dynamic stall:** the baseline delays are 3 and 1.5 chord transit times; keep the '
              '0.004 s rate filter. No changes were applied. The calculated lag sensitivity is conditional '
              'on the prescribed thickness, estimated fabric stiffness and tensions, laminar closure and kinematics. '
              'Do not interpret a fabric-response discrepancy as a measured stall coefficient. '
              'A 2-D reduced membrane is not a full 3-D sewn wing. '
              'Before changing any baseline, repeat with finer spatial and temporal resolution, a larger '
              'domain, a measured section profile, and a different operating point. A single steady '
              'condition cannot distinguish all effects of transition, acceleration and separation.', '',
              'The phase tables and machine-readable scores are under `results`. The corresponding '
              'native force hashes and mesh checks are in `observations/index.json`.', '']
    return '\n'.join(lines)


def figures(tables):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes = plt.subplots(2,3,figsize=(13,6.9),dpi=145,sharex=True)
    fig.patch.set_facecolor('#fafcfe')
    fig.subplots_adjust(top=.80,bottom=.17,left=.075,right=.975,hspace=.29,wspace=.23)
    fig.text(.045,.925,'bird3    /    Two accepted beats at matched phase',fontsize=18,
             color='#15334d',weight='bold')
    fig.text(.046,.872,'Shading shows ±1 standard deviation across CFD beats; positive thrust is forward.',
             fontsize=11,color='#536577')
    for col,name in enumerate(STATIONS):
        table = tables[name]
        axes[0,col].set_title(f"{name}   ·   {100*D['sections'][col]['eta']:.1f}% span",
                              loc='left',fontsize=11,weight='bold',pad=9)
        for row,c in enumerate(('CL','CT')):
            ax = axes[row,col]
            x = table['phase']
            y = table[c+'_cfd']
            spread = table[c+'_cfd_sigma']
            ax.fill_between(x,y-spread,y+spread,color='#2a5168',alpha=.15,lw=0)
            ax.axhline(0,color='#8d9fae',lw=.65)
            for suffix,label,color,style in [('cfd','OpenFOAM','#192d49','-'),
                                              ('plane','Planar dynamic stall','#008073','-'),
                                              ('static','Planar static separation','#8565a4',':'),
                                              ('wake','Native wake + stall','#c54c20','--')]:
                ax.plot(x,table[c+'_'+suffix],style,color=color,label=label,lw=1.8 if suffix=='cfd' else 1.35)
            ax.grid(color='#e4eaf1',lw=.65)
            ax.set_xlim(0,1)
            ax.set_xticks([0,.25,.5,.75,1])
            ax.tick_params(labelsize=9,length=0,pad=5)
            ax.spines[:].set_visible(False)
            if col==0:
                ax.set_ylabel('Lift coefficient' if row==0 else 'Thrust coefficient')
            if row==1:
                ax.set_xlabel('Cycle fraction')
    fig.legend(*axes[0,0].get_legend_handles_labels(),loc='lower center',ncol=4,frameon=False,
               fontsize=10,bbox_to_anchor=(.5,.015))
    fig.savefig(REPORT/'forces.png')
    plt.close(fig)


def sail_summary(stats,tables):
    rows = [
        '## Flexible sheet and frame accounting','',
        'Excursions are peak-to-peak across the accepted pair. The bow is a modal coordinate, '
        'not absolute camber. Frame forces include the sleeved spar and the diagonal where present.', '',
        '| Section | Hem (mm) | Bow (mm) | p95 coupling correction (µm) | Mean cloth CL / CT | Mean frame CL / CT |',
        '|---|---:|---:|---:|---:|---:|'
    ]
    for section, info in stats.items():
        rec=info['audit']
        tab=tables[section]
        rows.append(f"| {section} | {rec['hem_range_mm']:.4f} | {rec['bow_range_mm']:.4f} | "
                    f"{1.e6*rec['fsi_p95_m']:.4f} | "
                    f"{tab['CL_cloth'].mean():+.5f} / {tab['CT_cloth'].mean():+.5f} | "
                    f"{tab['CL_frame'].mean():+.5f} / {tab['CT_frame'].mean():+.5f} |")
    return '\n'.join(rows)+'\n'


def analyse():
    obs = json.loads((DATA/'index.json').read_bytes())
    model_index = json.loads((MODEL/'index.json').read_bytes())
    require(sha(SNAPSHOT)==obs['snapshot']==model_index['snapshot'],'Input mismatch')
    require(model_index['core']==D['core_sha256'] and model_index['adapter']==sha(ROOT/'probe.cpp'),
            'Model provenance mismatch')
    tables = {}
    stats = {}
    for name in STATIONS:
        stats[name],tables[name] = evaluate(name,obs['stations'][name],model_index)
    selection = choose(stats)
    REPORT.mkdir(exist_ok=True)
    for name in STATIONS:
        compare.write_columns(REPORT/(name+'-phase.csv'),tables[name])
    json_file(REPORT/'scores.json',dict(stations=stats,screen=selection))
    figures(tables)
    put(ROOT/'RECOMMENDATIONS.md',summary_text(stats,selection,tables)+'\n'+sail_summary(stats,tables)+'\n'+screening_text(obs))
    return selection


def package():
    """Export only reviewed tutorial files and completed phase data."""
    from distribution import release_files
    from native import dictionaries, settings
    from prepare import PERIOD
    body = {}
    for rel in release_files():
        source = ROOT / rel
        if source.name in ('controlDict','fvSolution'):
            folder = source.parent.parent
            meta = json.loads((folder/'section.json').read_bytes())
            first = PERIOD/128.
            init = dictionaries(folder,settings(),0.,first,meta['dt0_s'],first)
            body[rel] = init[source.name].encode()
        else:
            body[rel] = source.read_bytes()
    for rel in ('RECOMMENDATIONS.md','results/scores.json','results/forces.png',
                'model/index.json','observations/index.json','mesh-comparison.json'):
        body[rel]=(ROOT/rel).read_bytes()
    for name in STATIONS:
        for rel in (f'results/{name}-phase.csv',f'model/{name}-152.csv',f'model/{name}-304.csv'):
            body[rel]=(ROOT/rel).read_bytes()
    for item in DATA.glob('*.csv'):
        body[item.relative_to(ROOT).as_posix()]=item.read_bytes()
    log=[]
    for line in (ROOT/'changes.jsonl').read_text().splitlines():
        row=json.loads(line)
        record={key:value for key,value in row.items() if key in (
            'case','utc','action','simulated_s','beat','previous','current','settings',
            'epoch','ceiling','steps','success','segment','beats','start_dt','end_s',
            'checkpoint_interval','final_change_s','earliest_valid_pair_end','ranks','tail'
        )}
        log.append(json.dumps(record))
    body['observations/changes.jsonl']=('\n'.join(log)+'\n').encode()
    output=ROOT/'bird3-single-results.zip'
    temporary=output.with_suffix('.writing')
    with ZipFile(temporary,'w',compression=ZIP_DEFLATED,compresslevel=5) as archive:
        for name,blob in sorted(body.items()):
            archive.writestr(name,blob)
    with ZipFile(temporary) as archive:
        require(archive.testzip() is None and set(archive.namelist())==set(body),'Incomplete ZIP')
        for name,blob in body.items():
            require(archive.read(name)==blob,'Corrupt package member: '+name)
    temporary.replace(output)
    return dict(archive=output.name,sha256=sha(output),members=len(body))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--replay',action='store_true',help='Recompute from the selected two-beat windows')
    args = parser.parse_args()
    if not args.replay:
        ingest()
    chosen = analyse()
    if not args.replay:
        receipt=package()
        json_file(ROOT/'complete.json',dict(status='complete',decision=chosen,**receipt))
    print('Two-beat force analysis complete:', chosen['decision'])


if __name__=='__main__':
    main()
