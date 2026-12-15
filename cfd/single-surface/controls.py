# SPDX-License-Identifier: Apache-2.0
"""One source of settings for the initial decks and all subsequent checkpoints."""
import json
from flap import SNAPSHOT, foam_header

D = json.loads(SNAPSHOT.read_bytes())
PERIOD = 1.0/D['frequency_hz']
TARGETS = [
    # velocity absolute, final pressure absolute, intermediate pressure relative, flux relative
    (1.e-6, 3.e-6, 0.10, 0.10),
    (3.e-7, 1.e-6, 0.06, 0.05),
    (1.e-7, 3.e-7, 0.03, 0.02),
    (3.e-8, 1.e-7, 0.02, 0.01)
]


def settings(co=2.0,outer=4,level=1,limit=2160):
    velocity, pressure, rel, flux = TARGETS[level]
    assert 2<=co<=5 and 3<=outer<=8 and 0<=level<len(TARGETS)
    return dict(maxCo=float(co),outer=int(outer),level=level,step_limit=int(limit),
                UFinal=velocity,pFinal=pressure,pRelTol=rel,pcorrRelTol=flux)


def dictionaries(folder,cfg,begin,end,dt,spacing):
    extra = ' diagonal' if folder.name.startswith('s05-') else ''
    p = cfg['pFinal']
    u = cfg['UFinal']
    solution = foam_header('fvSolution')+f"""solvers
{{
    p
    {{
        solver                  GAMG;
        tolerance               {10*p:.9g};
        relTol                  {cfg['pRelTol']:.8g};
        smoother                GaussSeidel;
        cacheAgglomeration      true;
        agglomerator            faceAreaPair;
        nCellsInCoarsestLevel   20;
        mergeLevels             1;
        maxIter                 200;
    }}
    pFinal
    {{
        $p;
        tolerance               {p:.9g};
        relTol                  0;
    }}
    "pcorr.*"
    {{
        $p;
        tolerance               {10*p:.9g};
        relTol                  {cfg['pcorrRelTol']:.8g};
    }}
    U
    {{
        solver                  smoothSolver;
        smoother                symGaussSeidel;
        tolerance               {5*u:.9g};
        relTol                  0.05;
        maxIter                 80;
    }}
    UFinal
    {{
        $U;
        tolerance               {u:.9g};
        relTol                  0;
    }}
}}
PIMPLE
{{
    momentumPredictor           yes;
    nOuterCorrectors            {cfg['outer']};
    nCorrectors                 2;
    nNonOrthogonalCorrectors    1;
    correctPhi                  yes;
    checkMeshCourantNo          yes;
    moveMeshOuterCorrectors     yes;
}}
"""
    control = foam_header('controlDict')+f"""application pimpleFoam;
startFrom startTime;
startTime {begin:.14g};
stopAt endTime;
endTime {end:.16g};
deltaT {dt:.16g};
adjustTimeStep yes;
maxCo {cfg['maxCo']:.9g};
maxDeltaT {PERIOD/cfg['step_limit']:.16g};
writeControl adjustableRunTime;
writeInterval {spacing:.16g};
purgeWrite 0;
writeFormat ascii;
writePrecision 13;
writeCompression off;
timeFormat general;
timePrecision 12;
runTimeModifiable false;
functions
{{
    foilLoads
    {{
        type forces;
        libs ("libforces.so");
        patches (sleeve clothUpper clothLower hem{extra});
        rho rhoInf;
        rhoInf {D['rho_kg_m3']};
        CofR (0 0 0);
        log yes;
        writeControl timeStep;
        writeInterval 1;
    }}
    clothLoads
    {{
        type forces;
        libs ("libforces.so");
        patches (clothUpper clothLower hem);
        rho rhoInf;
        rhoInf {D['rho_kg_m3']};
        CofR (0 0 0);
        log no;
        writeControl timeStep;
        writeInterval 1;
    }}
    frameLoads
    {{
        type forces;
        libs ("libforces.so");
        patches (sleeve{extra});
        rho rhoInf;
        rhoInf {D['rho_kg_m3']};
        CofR (0 0 0);
        log no;
        writeControl timeStep;
        writeInterval 1;
    }}
}}
"""
    return {'fvSolution':solution, 'controlDict':control}


