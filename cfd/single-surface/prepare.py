#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Prepare the common 2-D native meshes and decompose only the currently active case."""
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import time

from flap import ROOT, GRIDS, SNAPSHOT, MAX_BEATS, foam_header, put, summary, sha

D = json.loads(SNAPSHOT.read_bytes())
FREQ = D['frequency_hz']
PERIOD = 1.0 / FREQ
STATIONS = {s['name']:s for s in D['sections']}
RANKS = len(os.sched_getaffinity(0))
MPI = ['mpirun.openmpi','--use-hwthread-cpus','--map-by','hwthread','--bind-to','hwthread',
       '-np',str(RANKS)]
MESHES = ROOT / 'cases'
STOP = ROOT / 'STOP'
CHANGELOG = ROOT / 'changes.jsonl'
CHECK = ROOT / 'mesh-check.json'


def now():
    return datetime.now(timezone.utc).isoformat(timespec='milliseconds')


def event(action, case=None, time_s=0.0, **details):
    record = dict(utc=now(),case=case,action=action,simulated_s=time_s,
                  beat=time_s*FREQ,**details)
    with CHANGELOG.open('a',encoding='utf8') as stream:
        stream.write(json.dumps(record,allow_nan=False)+'\n')
    print(json.dumps(record,allow_nan=False),flush=True)


def atomic(target, content):
    if not isinstance(content,str):
        content = json.dumps(content,indent=2,allow_nan=False)+'\n'
    target.parent.mkdir(parents=True,exist_ok=True)
    partial = target.with_suffix(target.suffix+'.new')
    put(partial,content)
    for retry in range(30):
        try:
            partial.replace(target)
            return
        except PermissionError:
            time.sleep(0.1)
    raise OSError('Cannot commit '+str(target))


def command(folder, args, filename):
    if STOP.exists():
        raise InterruptedError('STOP marker present')
    path = folder / filename
    with path.open('w') as output:
        task = subprocess.run(args,cwd=folder,env=dict(os.environ,PWD=str(folder)),
                              stdout=output,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL)
    text = path.read_text(errors='replace')
    if task.returncode:
        raise RuntimeError(f'{args[0]} failed in {folder}: '+text[-1400:])
    return text


from controls import dictionaries, settings
from mesh import write_mesh

SCHEMES = """ddtSchemes         { default backward; }
gradSchemes
{
    default         Gauss linear;
    grad(U)         cellLimited Gauss linear 1;
}
divSchemes
{
    default         none;
    div(phi,U)      Gauss linearUpwind grad(U);
    div((nuEff*dev2(T(grad(U))))) Gauss linear;
}
laplacianSchemes   { default Gauss linear limited 0.5; }
interpolationSchemes { default linear; }
snGradSchemes      { default limited 0.5; }
fluxRequired       { default no; p; pcorr; }
"""


def motion_dict(section, depth, geometry):
    cloth = D['fabric']
    coeffs = ' '.join(f'{coefficient:.17g}' for coefficient in D['beta_mean_cos_sin_rad'])
    dia = section['diagonal_mm']
    diagonal = dia['center_xi_z_mm'][0]*0.001 if dia else -1.0
    a,b = section['supports_m']
    return foam_header('dynamicMeshDict') + f"""dynamicFvMesh dynamicMotionSolverFvMesh;
motionSolverLibs ("libsingleSail.so");
motionSolver singleSail;
singleSailCoeffs
{{
    frequency {D['frequency_hz']:.17g};
    flapCoefficients ({coeffs});
    hingeRadius {section['radius_m']:.17g};
    hingeOffset {D['root_normal_m']:.17g};
    gain {D['gain_s'] * section['eta'] ** D['exponent']:.17g};
    twistLimit {D['limit_rad']};
    spar {section['spar_radius_m']:.17g};
    sleeve {section['sleeve_radius_m']:.17g};
    diagonalX {diagonal:.17g};
    clothRun {section['run_m']:.17g};
    clothRise {section['rise_m']:.17g};
    clothJoin {geometry['sleeve_join_m']:.17g};
    bay {b-a:.17g};
    positionInBay {(section['radius_m']-a)/(b-a):.17g};
    tipBay {'true' if section['outboard_is_sail_end'] else 'false'};
    depth {depth:.17g};
    airDensity {D['rho_kg_m3']};
    nu {D['assumed_nu_m2_s']};
    thickness {cloth['thickness_m']:.12g};
    modulus {cloth['E_Pa']:.12g};
    shear {cloth['G_Pa']:.12g};
    arealMass {cloth['effective_kg_m2']:.12g};
    chordTension {cloth['chord_pretension_N_m']};
    spanTension {cloth['span_pretension_N_m']};
    lineTension {cloth['leech_pretension_N']};
    lineDiameter {cloth['leech_diameter_m']};
}}
"""


def build_geometry(folder, section, level):
    if folder.exists():
        raise FileExistsError('Refusing to overwrite an existing mesh or campaign: '+str(folder))
    depth = 0.1*section['chord_m']
    geom = write_mesh(folder/'constant/polyMesh',D,section,level,depth)
    cloth = D['fabric']
    speed = D['speed_mps']
    angle = math.radians(D['alpha_deg'])
    inlet=f'({speed*math.cos(angle):.14g} {speed*math.sin(angle):.14g} 0)'
    walls = ['sleeve','clothUpper','clothLower','hem']
    if section['diagonal_mm']:
        walls.append('diagonal')
    if any(not geom['patch_sizes'].get(w) for w in walls):
        raise ValueError('Missing a wetted boundary')
    wall_vel = '\n'.join(f'    {tag} {{ type movingWallVelocity; value uniform (0 0 0); }}' for tag in walls)
    wall_pressure = '\n'.join(f'    {tag} {{ type fixedFluxPressure; value uniform 0; }}' for tag in walls)
    put(folder/'constant/dynamicMeshDict',motion_dict(section,depth,geom))
    put(folder/'constant/transportProperties',foam_header('transportProperties')+
        f"transportModel Newtonian;\nnu [0 2 -1 0 0 0 0] {D['assumed_nu_m2_s']:.12g};\n")
    put(folder/'constant/turbulenceProperties',foam_header('turbulenceProperties')+'simulationType laminar;\n')
    put(folder/'0/U',foam_header('U','volVectorField','0')+f"""dimensions [0 1 -1 0 0 0 0];
internalField uniform {inlet};
boundaryField
{{
{wall_vel}
    freestream {{ type fixedValue; value uniform {inlet}; }}
    exit {{ type inletOutlet; inletValue uniform {inlet}; value uniform {inlet}; }}
    sides {{ type empty; }}
}}
""")
    put(folder/'0/p',foam_header('p','volScalarField','0')+f"""dimensions [0 2 -2 0 0 0 0];
internalField uniform 0;
boundaryField
{{
{wall_pressure}
    freestream {{ type zeroGradient; }}
    exit {{ type fixedValue; value uniform 0; }}
    sides {{ type empty; }}
}}
""")
    dt = 0.12*cloth['thickness_m']*GRIDS[level]/speed
    put(folder/'system/fvSchemes',foam_header('fvSchemes')+SCHEMES)
    for name, content in dictionaries(folder,settings(),0.,PERIOD/128.,dt,PERIOD/128.).items():
        put(folder/'system'/name,content)
    put(folder/'system/decomposeParDict',foam_header('decomposeParDict')+
        f'numberOfSubdomains {RANKS};\nmethod scotch;\n')
    meta = dict(**section,**summary(D,section),**geom,grid=level,span_m=depth,dt0_s=dt,
                alpha_deg=D['alpha_deg'],density=D['rho_kg_m3'],speed_mps=D['speed_mps'],
                frequency_hz=FREQ,mode='single-surface',snapshot_sha256=sha(SNAPSHOT),
                material=cloth, solver_horizon_s=MAX_BEATS*PERIOD)
    atomic(folder/'section.json',meta)


def check(folder):
    import re
    log = command(folder,['checkMesh','-constant','-allGeometry','-allTopology'], 'checkMesh.log')
    meta = json.loads((folder/'section.json').read_bytes())
    def report(pattern):
        hit = re.search(pattern, log)
        return float(hit[1].rstrip('.')) if hit else None
    result = dict(cells=meta['cells'],
                  geometry='single-ply exposed sheet, round sleeve'+(', diagonal rod' if meta['diagonal_mm'] else ''),
                  passed='Mesh OK.' in log and 'Failed ' not in log,
                  max_non_orthogonality=report(r'non-orthogonality Max[:]\s*([0-9.eE+\-]+)'),
                  max_skewness=report(r'Max skewness =\s*([0-9.eE+\-]+)'),
                  min_volume_m3=report(r'Min volume =\s*([0-9.eE+\-]+)'),
                  max_aspect_ratio=report(r'Max aspect ratio =\s*([0-9.eE+\-]+)'),
                  small_edges='Edges too small' in log,
                  regions=report(r'Number of regions[:]\s*(\d+)'),
                  log_sha256=sha(folder/'checkMesh.log'),time_utc=now(),
                  files={str(p.relative_to(folder)):sha(p) for p in sorted((folder/'constant/polyMesh').glob('*')) if p.is_file()})
    manifest = json.loads(CHECK.read_bytes()) if CHECK.is_file() else {}
    manifest[folder.name]=result
    atomic(CHECK,manifest)
    print(folder.name, result['cells'], 'cells, mesh OK:',result['passed'], 'worst nonorthogonality:',
          result['max_non_orthogonality'],'skewness:',result['max_skewness'],flush=True)
    return result


def initialize(section,level):
    folder = MESHES/(section+'-'+level)
    if not folder.exists():
        build_geometry(folder,STATIONS[section],level)
    return check(folder)


def decompose(folder):
    marker = folder/'partitions.json'
    if marker.is_file():
        if json.loads(marker.read_bytes())['ranks']!=RANKS:
            raise ValueError('Changed number of ranks: do not mix checkpoints')
        return
    if any(folder.glob('processor[0-9]*')):
        raise RuntimeError('Unverified existing partition; inspect instead of overwriting.')
    info = foam_header('decomposeParDict')+f'numberOfSubdomains {RANKS};\nmethod scotch;\n'
    atomic(folder/'system/decomposeParDict',info)
    event('partition_begin',folder.name,ranks=RANKS)
    command(folder,['decomposePar','-time','0'],'decompose.log')
    if not all((folder/f'processor{rank}/0/U').is_file() for rank in range(RANKS)):
        raise RuntimeError('Missing decomposed fields')
    parallel_check(folder)


def parallel_check(folder):
    log = command(folder,MPI+['checkMesh','-parallel','-constant'],'checkMesh-parallel.log')
    if 'Mesh OK.' not in log:
        raise ValueError('MPI mesh check did not pass')
    atomic(folder/'partitions.json',dict(utc=now(),ranks=RANKS))
    event('mpi_mesh_OK',folder.name,ranks=RANKS)


if __name__=='__main__':
    # Preparation only. No decomposition, PIMPLE, reference or structural solve.
    reports = []
    for level in GRIDS:
        for section in ('s09','s05','s11'):
            reports.append(initialize(section,level))
    if not all(report['passed'] for report in reports):
        raise SystemExit('Review checkMesh logs; do not launch.')
