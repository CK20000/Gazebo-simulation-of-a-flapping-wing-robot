#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Build a local reference if needed, verify speed options, then continue.

The released templates never receive state. All run data belong under work/.
"""
from pathlib import Path
import hashlib
import json
import math
import os
import re
import shutil
import subprocess
import sys
import traceback

SOURCE = Path(__file__).resolve().parents[1]
ROOT = SOURCE / 'work'
HERE = ROOT / 'continuation'
sys.path.insert(0, str(SOURCE))
os.chdir(ROOT)

import numpy as np

import prepare
import native
import controls
import pairs
import campaign
import scatter
import transfer

CONFIG = json.loads((HERE / 'continuation.json').read_bytes())
RECORD = HERE / 'state.json'
ERRORS = HERE / 'error.log'
MESHES = prepare.MESHES
STOP = prepare.STOP
LOCK = campaign.LOCK
FREQ = prepare.FREQ
PERIOD = prepare.PERIOD
SEED = {}
NUMERICAL = ('C', 'L', 'N')
ORIGINAL_RANKS = prepare.RANKS
ORIGINAL_MPI = list(prepare.MPI)


def available_cores():
    allowed = os.sched_getaffinity(0)
    rows = subprocess.check_output(['lscpu', '-p=CPU,CORE,SOCKET'], text=True)
    cores = set()
    for row in rows.splitlines():
        if not row or row.startswith('#'):
            continue
        cpu, core, socket = row.split(',')
        if int(cpu) in allowed:
            cores.add((socket, core))
    if len(cores) < 2:
        raise SystemExit('This MPI campaign needs at least two visible cores.')
    return len(cores)


NEW_RANKS = min(CONFIG['ranks']['count'], available_cores())
NEW_MPI = ['mpirun.openmpi', '--nooversubscribe'] + CONFIG['ranks']['placement'] + ['-np', str(NEW_RANKS)]
event = prepare.event
atomic = prepare.atomic
now = prepare.now


def sha(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def set_ranks(count, mpi):
    for module in (prepare, native, campaign, pairs):
        if hasattr(module, 'RANKS'):
            module.RANKS = count
        if hasattr(module, 'MPI'):
            module.MPI = list(mpi)
    if native.RANKS != count or prepare.RANKS != count or native.MPI != list(mpi):
        raise RuntimeError('Rank settings were not applied')


def build_cfg(active, grid):
    base = CONFIG['base_numerics']
    options = CONFIG['improvements']
    co = options['C']['maxCo'] if 'C' in active else base['maxCo']
    cfg = controls.settings(co, base['outer'], base['level'], base['step_limit'][grid])
    if 'C' in active:
        cfg['max_dt_s'] = options['C']['max_dt_s']
    if 'L' in active:
        cfg['last_only'] = True
    if 'N' in active:
        cfg['nonorth'] = options['N']['nNonOrthogonalCorrectors']
    return cfg


def numerics_in(cfg):
    found = []
    if cfg.get('max_dt_s'):
        found.append('C')
    if cfg.get('last_only'):
        found.append('L')
    if 'nonorth' in cfg:
        found.append('N')
    return found


ORIGINAL_DICTIONARIES = controls.dictionaries


def replace_one(pattern, replacement, text):
    result, count = re.subn(pattern, replacement, text, count=1, flags=re.M)
    if count != 1:
        raise ValueError('Expected exactly one match for ' + pattern)
    return result


def improved_dictionaries(folder, cfg, begin, end, dt, spacing):
    base = ORIGINAL_DICTIONARIES(folder, cfg, begin, end, dt, spacing)
    control, solution = base['controlDict'], base['fvSolution']
    if cfg.get('max_dt_s'):
        limit = min(PERIOD / cfg['step_limit'], cfg['max_dt_s'])
        control = replace_one(r'^maxDeltaT\s+[^;]+;', f'maxDeltaT {limit:.16g};', control)
    if cfg.get('last_only'):
        solution = replace_one(r'^(\s*)moveMeshOuterCorrectors\s+yes;',
                               r'\1moveMeshOuterCorrectors     yes;\n\1finalOnLastPimpleIterOnly   yes;', solution)
    if 'nonorth' in cfg:
        solution = replace_one(r'^(\s*nNonOrthogonalCorrectors\s+)\d+;',
                               r'\g<1>' + str(int(cfg['nonorth'])) + ';', solution)
    # Each case has its own abort trigger. Never give the file-removing
    # function object the global work/STOP marker.
    block = """    bird3StopAtWrite
    {
        type abort;
        libs ("libutilityFunctionObjects.so");
        action writeNow;
        file "%s";
    }
""" % (folder / 'bird3StopAtWrite')
    control = replace_one(r'^functions\s*\{\n', 'functions\n{\n'+block, control)
    return {'controlDict': control, 'fvSolution': solution}


native.dictionaries = improved_dictionaries
ORIGINAL_VALID = native.valid_checkpoint


def seed_record(folder):
    marker = folder / 'seed.json'
    return json.loads(marker.read_bytes()) if marker.is_file() else None


def valid_seed(folder, t):
    """Checkpoint test for a fresh seed: U, p, moved points and sail state on every rank."""
    record = seed_record(folder)
    stamp = record['stamp']
    meta = native.read_json(folder / 'section.json')
    n = meta['n_boundary']
    initial = native.read_list(folder / 'constant/polyMesh/points')[:n, :2]
    current = np.full_like(initial, np.nan)
    state = None
    for rank in range(native.RANKS):
        proc = folder / f'processor{rank}'
        checkpoint = proc / stamp
        for key in ('p', 'U', 'polyMesh/points', 'sailState.dat'):
            if not (checkpoint / key).is_file() or (checkpoint / key).stat().st_size < 20:
                raise ValueError('Incomplete seed ' + str(checkpoint / key))
        for key in ('p', 'U', 'polyMesh/points'):
            with (checkpoint / key).open('rb') as handle:
                handle.seek(-90, 2)
                if b'***' not in handle.read():
                    raise ValueError('No end marker in seed ' + str(checkpoint / key))
        saved = np.loadtxt(checkpoint / 'sailState.dat', ndmin=1)
        if saved.shape != (10,) or not np.all(np.isfinite(saved)) or abs(saved[0] - t) > 1e-9:
            raise ValueError('Unverified structural seed state')
        if state is None:
            state = saved
        elif not np.allclose(saved, state, rtol=1e-12, atol=1e-14):
            raise ValueError('Different structural seed on different ranks')
        mapping = native.read_list(proc / 'constant/polyMesh/pointProcAddressing')[:, 0].astype(int)
        selected = (mapping >= 0) & (mapping < n)
        if selected.any():
            current[mapping[selected]] = native.read_list(checkpoint / 'polyMesh/points')[selected, :2]
    if not np.all(np.isfinite(current)):
        raise ValueError('Incomplete reconstructed seed walls')
    expected = native.deformed_points(initial, state[2:6], meta, t)
    error = float(np.max(np.linalg.norm(current - expected, axis=1)))
    if error > 1e-5 * meta['chord_m']:
        raise ValueError(f'Seed wall geometry differs by {error} m')
    return dict(time_s=t, stamp=stamp, wall_error_m=error, modal_state=state[2:].tolist())


def valid_checkpoint(folder, t):
    record = seed_record(folder)
    if record is not None and abs(t - record['time_s']) < 1e-10:
        return valid_seed(folder, t)
    return ORIGINAL_VALID(folder, t)


native.valid_checkpoint = valid_checkpoint
campaign.valid_checkpoint = valid_checkpoint


def mesh_check(folder):
    try:
        log = prepare.command(folder, ['checkMesh', '-constant', '-allGeometry', '-allTopology'], 'checkMesh-ring.log')
    except RuntimeError as problem:
        return dict(passed=False, reason=str(problem)[:400])
    worst = re.search(r'non-orthogonality Max[:]\s*([0-9.eE+\-]+)', log)
    skew = re.search(r'Max skewness =\s*([0-9.eE+\-]+)', log)
    return dict(passed='Mesh OK.' in log and 'Failed ' not in log,
                max_non_orthogonality=float(worst[1]) if worst else None,
                max_skewness=float(skew[1].rstrip('.')) if skew else None)


def save_record(record):
    atomic(RECORD, record)


def unique_name(base):
    name = base
    k = 1
    while (MESHES / name).exists():
        k += 1
        name = f'{base}-r{k}'
    return name


def progress(stage, case, cfg=None):
    atomic(native.PROGRESS, dict(stage=stage, case=case, utc=now(), ranks=native.RANKS, settings=cfg))


def control_files(folder, cfg):
    files = improved_dictionaries(folder, cfg, 0.0, PERIOD / 128, SEED['first_dt_s'], PERIOD / 128)
    for key, text in files.items():
        atomic(folder / 'system' / key, text)


def build_seeded_case(name, source, kind, ring_name, cfg):
    """New case folder: copied inputs, optional RING points, decomposition and split matched-phase seed."""
    folder = MESHES / name
    src = MESHES / source
    folder.mkdir(exist_ok=False)
    shutil.copytree(src / 'constant', folder / 'constant')
    shutil.copytree(src / '0', folder / '0')
    (folder / 'system').mkdir()
    shutil.copy2(src / 'system/fvSchemes', folder / 'system/fvSchemes')
    shutil.copy2(src / 'section.json', folder / 'section.json')
    control_files(folder, cfg)
    check = None
    if ring_name:
        shutil.copy2(HERE / 'meshes' / ring_name / 'points', folder / 'constant/polyMesh/points')
        check = mesh_check(folder)
        event('ring_mesh_check', name, 0.0, result=check)
        if not check['passed']:
            return folder, dict(mesh='ring', mesh_check=check, ready=False)
    mesh = 'ring' if ring_name else 'original'
    progress('partitioning', name, cfg)
    prepare.decompose(folder)
    stamp = SEED['stamp']
    label = f'{kind}-{mesh}'
    transfer.make(MESHES / CONFIG['reference_case'], folder, stamp)
    scatter.distribute(folder, stamp, native.RANKS, False)
    atomic(folder / 'seed.json', dict(time_s=SEED['time_s'], stamp=stamp, seed=label, mesh=mesh, source=SEED['source']))
    pose = valid_seed(folder, SEED['time_s'])
    event('seed_ready', name, SEED['time_s'], seed=label, mesh=mesh, ranks=native.RANKS, pose=pose)
    return folder, dict(mesh=mesh, mesh_check=check, ready=True)


def warm_state(cfg, reason):
    t0 = SEED['time_s']
    return dict(t=t0, epoch_s=t0, epoch=0, cfg=cfg, dt=SEED['first_dt_s'], ceiling=cfg['maxCo'], pieces=[],
                repairs=0, consecutive_warnings=0, last_pose_error=0., reason=reason,
                next_test=int(math.ceil(t0 * FREQ - 1e-8)) + 2, changed=False, attempts=0)


def cold_state(folder, cfg):
    meta = native.read_json(folder / 'section.json')
    return dict(t=0.0, epoch_s=0.0, epoch=0, cfg=cfg, dt=meta['dt0_s'], ceiling=cfg['maxCo'], pieces=[],
                repairs=0, consecutive_warnings=0, last_pose_error=0.,
                reason='Continuation settings with the adopted improvements', next_test=2, changed=False, attempts=0)


def speed(folder):
    steps = 0
    seconds = 0.0
    for summary in sorted((folder / 'history').glob('*/summary.json')):
        data = native.read_json(summary)
        steps += data['steps']
        seconds += data['elapsed_s']
    return dict(steps=steps, wall_s=round(seconds, 1), ms_per_step=round(1000 * seconds / steps, 1) if steps else None)


ORIGINAL_SAFER = campaign.safer


def safer(folder, state, reason, repair):
    """First remove numerical improvements (no smaller time step); afterwards the original rules."""
    active = numerics_in(state['cfg'])
    if not active:
        return ORIGINAL_SAFER(folder, state, reason, repair)
    base = CONFIG['base_numerics']
    new = controls.settings(base['maxCo'], base['outer'], base['level'], state['cfg']['step_limit'])
    state['ceiling'] = new['maxCo']
    event('improvements_removed', folder.name, state['t'], removed=active, reason=reason)
    campaign.change(folder, state, new, 'Improvements removed after: ' + reason, repair)


campaign.safer = safer




def verified_time(folder, t):
    checked = valid_checkpoint(folder, t)
    if seed_record(folder) and abs(t - SEED['time_s']) < 1e-10:
        return checked
    for rank in range(native.RANKS):
        root = folder / f'processor{rank}' / checked['stamp']
        for field in ('U_0', 'Uf', 'Uf_0', 'V0', 'meshPhi', 'uniform/time'):
            item = root / field
            if not item.is_file() or item.stat().st_size < 100:
                raise ValueError('Incomplete checkpoint field: ' + str(item))
        clock = (root / 'uniform/time').read_text()
        if abs(float(re.search(r'\bvalue\s+([^;]+);', clock)[1]) - t) > 1e-9:
            raise ValueError('Checkpoint clock mismatch on rank ' + str(rank))
    return checked


def solve_interval(folder, state):
    # A pause is not a failed interval or a change of numerical epoch. Preserve
    # its accepted prefix and continue to the old scheduled write/endpoint.
    while True:
        if STOP.exists():
            raise InterruptedError('Stopped by local marker')
        remaining = state.get('partial')
        begin = state['t']
        if remaining:
            verified_time(folder, begin)
            goal = remaining['goal']
            regular = remaining['regular']
            endpoint = remaining['next_end']
            spacing = remaining['next_spacing']
            carry = remaining['monitor']
        else:
            endpoint, spacing = campaign.epochs(folder, state)
            goal, regular = endpoint, spacing
            carry = {}
        tag = f"{state['attempts'] + 1:04d}"
        result = native.solve(folder, state['cfg'], begin, endpoint, state['dt'], spacing,
                              tag, state['reason'], continuation=carry)
        state['attempts'] += 1
        if not result['success'] or (not result['operator_pause'] and abs(endpoint-goal)<1e-10):
            state.pop('partial', None)
            return tag, result
        t = result['final_s']
        if not begin < t < goal:
            raise RuntimeError('Unexpected paused time; retaining all files for review')
        verified_time(folder, t)
        changed = state['changed']
        campaign.commit(folder, state, tag, t, result['dt'], state['reason'])
        state['changed'] = changed
        # Preserve prior write boundaries and don't adapt just because a
        # short piece has closed. A boundary exactly at t is already saved.
        ahead = max(1, math.ceil((goal-t) / regular - 1e-8))
        boundary = goal - (ahead-1)*regular
        if boundary - t < 0.5*result['dt']:
            boundary = min(goal, boundary + regular)
        if abs((boundary-t) - regular) < 1e-10:
            next_end, next_spacing = goal, regular
        else:
            next_end, next_spacing = boundary, boundary-t
        state['partial'] = dict(goal=goal, regular=regular, next_end=next_end,
                                next_spacing=next_spacing, monitor=carry)
        campaign.save(folder, state)
        if result['operator_pause']:
            event('pause_checkpoint', folder.name, t, segment=tag, epoch=state['epoch'],
                  steps=carry['count'], remaining_to=goal, ranks=native.RANKS)
            raise InterruptedError('Paused at verified checkpoint')


def run_production(folder, state):
    """Original adaptive segment rules (finish_segment, recover, adjust) with the patched safer()."""
    history = sorted((folder / 'history').glob('[0-9][0-9][0-9][0-9]')) if (folder / 'history').is_dir() else []
    if history:
        if state['t'] > 0:
            valid_checkpoint(folder, state['t'])
        campaign.quarantine(folder, history[-1], state['t'])
        state['attempts'] = max(state['attempts'], max(int(p.name) for p in history))
    while True:
        if STOP.exists():
            raise InterruptedError('Stopped by local marker')
        tag, result = solve_interval(folder, state)
        if campaign.finish_segment(folder, state, tag, result):
            return folder


def run_check_case(folder, state, max_beat):
    """No adaptive change inside a check: a solver failure or an unrepeatable pair ends it."""
    while True:
        if STOP.exists():
            raise InterruptedError('Stopped by local marker')
        tag, result = solve_interval(folder, state)
        campaign.save(folder, state)
        if not result['success']:
            if result['reason'] == 'operator stop' or STOP.exists():
                raise InterruptedError('Stopped by local marker')
            return dict(passed=False, reason='solver stopped: ' + result['reason'])
        campaign.commit(folder, state, tag, result['final_s'], result['dt'], 'Improvement check continuation')
        campaign.save(folder, state)
        if abs(state['t'] * FREQ - state['next_test']) < 1e-7:
            beat = state['next_test']
            if pairs.paired_forces(folder, state, beat):
                return dict(passed=True, reason='repeatable pair', last_beat=beat)
            info = native.read_json(folder / 'pairs' / f"e{state['epoch']:02d}-b{beat:02d}.json")
            if not info['diagnostic']['clean'] or beat >= max_beat:
                return dict(passed=False, reason='pair not clean or not repeatable', last_beat=beat)
            state['next_test'] += 1
            campaign.save(folder, state)


def equivalence(reference, candidate):
    """Same test as pairs.compare_grids: phase-mean lift, thrust and four sail modes."""
    first, f = pairs.accepted(reference)
    second, g = pairs.accepted(candidate)
    bins = pairs.BINS
    checks = pairs.agreement(f[:, 1:3].reshape(2, bins, 2).mean(axis=0), g[:, 1:3].reshape(2, bins, 2).mean(axis=0))
    checks['shape'] = pairs.shape_agreement(f[:, 11:15].reshape(2, bins, 4).mean(axis=0),
                                            g[:, 11:15].reshape(2, bins, 4).mean(axis=0))
    checks['agrees'] = bool(checks['agrees'] and checks['shape']['agrees'])
    return checks


def improvement_check(record):
    reference = MESHES / CONFIG['reference_case']
    pairs.accepted(reference)
    results = record.setdefault('checks', [])
    for index, active in enumerate(CONFIG['check']['order'], 1):
        earlier = [r for r in results if r['index'] == index]
        if earlier:
            if earlier[-1]['passed']:
                return set(active)
            continue
        cfg = build_cfg(active, 'coarse')
        pending = record.get('running_check')
        label = '+'.join(['R'] + list(active))
        if pending:
            if pending['index'] != index or pending['active'] != ['R'] + list(active):
                raise RuntimeError('Improvement check identity changed; inspect before continuing')
            entry = dict(pending)
            name = entry['case']
            folder = MESHES / name
            state = native.read_json(folder / 'state.json')
            if state['cfg'] != cfg:
                raise RuntimeError('Checkpoint controls changed')
            verified_time(folder, state['t'])
            built = {'ready': True}
            event('improvement_check_resume', name, state['t'], active=entry['active'], ranks=native.RANKS)
        else:
            name = unique_name(f"{CONFIG['reference_case']}-check-{index}")
            progress('improvement check ' + label, name, cfg)
            event('improvement_check_start', name, SEED['time_s'], active=['R'] + list(active),
                  settings=cfg, ranks=native.RANKS)
            ring = 's09-coarse-check' if 'M' in active else None
            folder, built = build_seeded_case(name, CONFIG['reference_case'], 'check', ring, cfg)
            entry = dict(index=index, case=name, active=['R'] + list(active), mesh=built['mesh'])
            if built['ready']:
                state = warm_state(cfg, 'Improvement check ' + label)
                campaign.save(folder, state)
                record['running_check'] = dict(entry)
                save_record(record)
        if not built['ready']:
            entry.update(passed=False, reason='RING mesh failed the native mesh check', mesh_check=built['mesh_check'])
        else:
            if (folder / 'accepted.json').is_file():
                receipt, _ = pairs.accepted(folder)
                outcome = dict(passed=True, reason='repeatable pair', last_beat=receipt['diagnostic']['beats'][-1])
            else:
                outcome = run_check_case(folder, state, SEED['last_beat'] + CONFIG['check']['max_extra_beats'])
            entry.update(outcome)
            if outcome['passed']:
                checks = equivalence(reference, folder)
                entry['equivalence'] = checks
                entry['passed'] = checks['agrees']
                if not checks['agrees']:
                    entry['reason'] = 'Differs from accepted s09-coarse pair by more than the acceptance limits'
            entry['speed'] = speed(folder)
        record.pop('running_check', None)
        results.append(entry)
        save_record(record)
        event('improvement_check', name, SEED['time_s'], passed=entry['passed'], active=entry['active'],
              reason=entry.get('reason'), equivalence=entry.get('equivalence'), speed=entry.get('speed'))
        if entry['passed']:
            return set(active)
    return None


def ranks_label():
    return 'R' if native.MPI == NEW_MPI else f'original {ORIGINAL_RANKS} ranks'


def medium_stage(record, active, attempt):
    entries = record.setdefault('medium', {})
    key = str(attempt)
    if key in entries:
        folder = MESHES / entries[key]['case']
        if not (folder / 'accepted.json').exists():
            run_production(folder, native.read_json(folder / 'state.json'))
        return folder
    cfg = build_cfg(active, 'medium')
    name = unique_name(f"{CONFIG['medium']['case_prefix']}{attempt}")
    progress('preparing warm start', name, cfg)
    folder, built = build_seeded_case(name, 's09-medium', 'medium', 's09-medium' if 'M' in active else None, cfg)
    if not built['ready']:
        event('improvements_removed', name, SEED['time_s'], removed=['M'], reason='RING mesh failed the native mesh check')
        name = unique_name(name + '-original')
        folder, built = build_seeded_case(name, 's09-medium', 'medium', None, cfg)
    state = warm_state(cfg, 'Warm start from the accepted s09-coarse matched-phase flow and sail state')
    campaign.save(folder, state)
    entries[key] = dict(case=name, active=[ranks_label()] + sorted(active), mesh=built['mesh'])
    save_record(record)
    event('warm_start', name, SEED['time_s'], reason=CONFIG['medium']['reason'], active=entries[key]['active'],
          mesh=built['mesh'], ranks=native.RANKS)
    run_production(folder, state)
    return folder


def grid_stage(record, adopted):
    outcome = record.get('grid_outcome') or dict(protocol='matched-phase two-beat tests', station='s09',
                                               thresholds=pairs.TOL, comparisons=[], selected=None,
                                               ranks=native.RANKS, continuation=True)
    sequence = [set(adopted)]
    if set(adopted) & {'C', 'L', 'N', 'M'}:
        sequence.append(set())
    coarse = MESHES / CONFIG['reference_case']
    for attempt, active in enumerate(sequence, 1):
        if attempt <= len(outcome['comparisons']):
            comparison = outcome['comparisons'][attempt - 1]
        else:
            medium = medium_stage(record, active, attempt)
            comparison = pairs.compare_grids(coarse, medium)
            comparison['active'] = [ranks_label()] + sorted(active)
            outcome['comparisons'].append(comparison)
            record['grid_outcome'] = outcome
            save_record(record)
        if comparison['assessment']['agrees']:
            outcome['selected'] = 'coarse'
            atomic(campaign.MESH_REPORT, outcome)
            return active
        if attempt < len(sequence):
            event('improvements_removed', comparison['high'], SEED['time_s'], removed=sorted(active),
                  reason='s09-medium with improvements disagrees with accepted s09-coarse; medium repeated without them')
    atomic(campaign.MESH_REPORT, outcome)
    raise RuntimeError('No adjacent mesh pair agreed. Retain all grid evidence, no selection.')


def station_stage(record, adopted):
    report = json.loads((HERE / 'meshes/ring-report.json').read_bytes())
    stations = record.setdefault('stations', {})
    for section in CONFIG['stations']:
        folder = MESHES / f'{section}-coarse'
        if (folder / 'accepted.json').exists():
            continue
        info = stations.setdefault(folder.name, {})
        cfg = build_cfg(adopted, 'coarse')
        if not (folder / 'partitions.json').exists():
            if 'mesh' not in info:
                keep = HERE / 'meshes' / folder.name
                for source, copy in ((folder / 'constant/polyMesh/points', keep / 'points.original'),
                                     (folder / 'system/decomposeParDict', keep / 'decomposeParDict.prepared'),
                                     (folder / 'system/controlDict', keep / 'controlDict.prepared'),
                                     (folder / 'system/fvSolution', keep / 'fvSolution.prepared')):
                    if not copy.exists():
                        shutil.copy2(source, copy)
                info['mesh'] = 'original'
                if 'M' in adopted:
                    target = folder / 'constant/polyMesh/points'
                    if sha(target) != report[folder.name]['source_sha256']:
                        raise RuntimeError('Unexpected mesh in ' + folder.name + '; inspect before running')
                    shutil.copy2(keep / 'points', target)
                    check = mesh_check(folder)
                    event('ring_mesh_check', folder.name, 0.0, result=check)
                    if check['passed']:
                        info.update(mesh='ring', mesh_check=check)
                    else:
                        shutil.copy2(keep / 'points.original', target)
                        info.update(mesh='original', ring_rejected=check)
                        event('improvements_removed', folder.name, 0.0, removed=['M'],
                              reason='RING mesh failed the native mesh check')
                save_record(record)
            progress('partitioning', folder.name, cfg)
            if any(folder.glob('processor[0-9]*')):
                # A stop can arrive between decomposePar and its mesh audit.
                if not all((folder / f'processor{i}/0/U').is_file() for i in range(native.RANKS)):
                    raise RuntimeError('Incomplete partitioning; retained for review')
                prepare.parallel_check(folder)
            else:
                prepare.decompose(folder)
        state = native.read_json(folder / 'state.json') if (folder / 'state.json').is_file() else cold_state(folder, cfg)
        campaign.save(folder, state)
        info['active'] = [ranks_label()] + sorted(adopted)
        save_record(record)
        event('station_start', folder.name, state['t'], active=info['active'], mesh=info['mesh'], ranks=native.RANKS)
        run_production(folder, state)


def local_reference(record):
    """Obtain or reuse a clean local reference before changing any MPI layout."""
    folder = MESHES / CONFIG['reference_case']
    if not (folder / 'accepted.json').is_file():
        if record.get('reference'):
            raise RuntimeError('Missing accepted reference. Restore the original work directory.')
        progress('preparing local reference', folder.name, controls.settings())
        prepare.decompose(folder)
        state_path = folder / 'state.json'
        if state_path.is_file():
            state = native.read_json(state_path)
        else:
            state = campaign.blank(folder)
            campaign.save(folder, state)
        run_production(folder, state)
    receipt, _ = pairs.accepted(folder)
    state = native.read_json(folder / 'state.json')
    final = int(receipt['diagnostic']['beats'][-1])
    if abs(state['t'] * FREQ - final) > 1e-7:
        raise ValueError('Reference pair does not end at the local checkpoint')
    pose = verified_time(folder, state['t'])
    signature = dict(beats=receipt['diagnostic']['beats'], receipt=sha(folder / 'accepted.json'),
                     csv=sha(folder / 'pairs' / (receipt['stem'] + '.csv')), stamp=pose['stamp'],
                     original_ranks=ORIGINAL_RANKS, candidate_ranks=NEW_RANKS)
    if record.get('reference', signature) != signature:
        raise RuntimeError('Reference or CPU allocation changed; do not mix restarts')
    record['reference'] = signature
    save_record(record)
    first_dt = min(state['dt'], CONFIG['improvements']['C']['max_dt_s'])
    SEED.update(time_s=pose['time_s'], stamp=pose['stamp'], first_dt_s=first_dt,
                source=folder.name, last_beat=final)
    event('local_reference', folder.name, pose['time_s'], beats=signature['beats'])


def release_stage():
    event('CFD_complete', selected='coarse')
    atomic(native.PROGRESS, dict(stage='complete', utc=now(), grid='coarse', ranks=native.RANKS))


def main():
    if STOP.exists() or LOCK.exists():
        raise SystemExit('A STOP marker or controller lock is present; nothing was started.')
    if ORIGINAL_RANKS < NEW_RANKS:
        raise SystemExit('Fewer logical processors than the selected rank count.')
    for tool in ('pimpleFoam', 'mpirun.openmpi', 'checkMesh', 'decomposePar'):
        if not shutil.which(tool):
            raise SystemExit('Missing ' + tool)
    record = native.read_json(RECORD) if RECORD.is_file() else {}
    with LOCK.open('x') as handle:
        print(os.getpid(), file=handle)
    try:
        local_reference(record)
        if STOP.exists():
            raise InterruptedError('Stopped by local marker')
        set_ranks(NEW_RANKS, NEW_MPI)
        event('continuation_start', ranks=NEW_RANKS, mpi=NEW_MPI, resumed=bool(record),
              improvements={key: value['name'] for key, value in CONFIG['improvements'].items()},
              rank_reason=CONFIG['ranks']['reason'], warm_start_reason=CONFIG['medium']['reason'])
        if 'adopted' not in record:
            adopted = improvement_check(record)
            if adopted is None:
                record.update(adopted=[], ranks=ORIGINAL_RANKS)
                event('improvements_rejected',
                      reason='No checked set matched accepted s09-coarse pair; the original configuration continues')
            else:
                record.update(adopted=sorted(adopted), ranks=NEW_RANKS, candidate_ranks=True)
                event('improvements_adopted', active=['R'] + sorted(adopted), ranks=NEW_RANKS)
            save_record(record)
        if record.get('candidate_ranks', False):
            set_ranks(NEW_RANKS, NEW_MPI)
        else:
            set_ranks(ORIGINAL_RANKS, ORIGINAL_MPI)
        if 'grid' not in record:
            final = grid_stage(record, set(record['adopted']))
            record['grid'] = dict(selected='coarse', adopted=sorted(final))
            save_record(record)
        station_stage(record, set(record['grid']['adopted']))
        if STOP.exists():
            raise InterruptedError('Stopped by local marker')
        release_stage()
    except BaseException as problem:
        atomic(ERRORS, traceback.format_exc())
        event('campaign_stopped', reason=str(problem))
        atomic(native.PROGRESS, dict(stage='stopped', utc=now(), error=str(problem)))
        raise
    finally:
        LOCK.unlink(missing_ok=True)


if __name__ == '__main__':
    main()
