# SPDX-License-Identifier: Apache-2.0
"""Make a fresh-history, matched-phase initial condition from a local accepted pair.

A pause is different: the supervisor resumes the exact processor checkpoint
and its full history. This transfer runs only for a NEW check or medium grid.
"""
import re
import shutil

import numpy as np
from scipy.spatial import cKDTree

import meshtools
import native
import scatter


def grid(folder, state):
    mesh = meshtools.load_mesh(folder)
    meta = native.read_json(folder / 'section.json')
    tri = meshtools.cell_triangles(mesh)
    xyz = mesh['points']
    original = meshtools.signed_area(xyz[:, :2], tri)
    xyz[:, :2] = native.deformed_points(xyz[:, :2], state[2:6], meta, state[0])
    moved = meshtools.signed_area(xyz[:, :2], tri)
    if not np.isfinite(xyz).all() or not np.all(original * moved > 0):
        raise ValueError('Invalid deformed seed mesh')
    mesh['triangles'] = xyz[tri, :2]
    mesh['patches'] = scatter.patches(folder / 'constant/polyMesh/boundary')
    return mesh


def gather(source, stamp, mesh):
    """Join native cell and physical patch fields by global ID, not file order."""
    ranks = native.read_json(source / 'partitions.json')['ranks']
    hits = np.zeros(mesh['n_cells'], dtype=int)
    fields = {}
    for key, width in [('U', 3), ('p', 1)]:
        cells = np.full((mesh['n_cells'], width), np.nan)
        faces = np.full((len(mesh['owner']), width), np.nan)
        fields[key] = cells, faces
    for rank in range(ranks):
        proc = source / f'processor{rank}'
        pm = proc / 'constant/polyMesh'
        ids = native.read_list(pm / 'cellProcAddressing').astype(int).ravel()
        fids = native.read_list(pm / 'faceProcAddressing').astype(int).ravel()
        np.add.at(hits, ids, 1)
        local = scatter.patches(pm / 'boundary')
        for name, (cells, faces) in fields.items():
            raw = (proc / stamp / name).read_text()
            body, patches = raw.split('internalField', 1)[1].split(';', 1)
            cells[ids] = scatter.values(body.strip(), len(ids), cells.shape[1])
            for patch, block in re.findall(r'(\w+)\s*\{([^{}]+)\}', patches):
                if patch == 'sides' or patch not in mesh['patches']:
                    continue
                target = fids[local[patch]] - 1
                match = re.search(r'\bvalue\s+([^;]+);', block)
                if target.size and match:
                    faces[target] = scatter.values(match[1].strip(), len(target), cells.shape[1])
    if not np.all(hits == 1):
        raise ValueError('Incomplete or overlapping MPI cell addressing')
    return fields


def cell_ids(first, second):
    """Copy the containing coarse volume, avoiding blends through the thin sail."""
    if len(first) == len(second):
        return np.arange(len(first))
    targets = second.mean(axis=1)
    ids = cKDTree(first.mean(axis=1)).query(targets, k=16)[1]
    chosen = ids[:, 0].copy()
    found = np.zeros(len(targets), dtype=bool)
    for column in ids.T:
        corners = first[column]
        left = corners - targets[:, None, :]
        right = np.roll(left, -1, axis=1)
        cross = left[:, :, 0]*right[:, :, 1] - left[:, :, 1]*right[:, :, 0]
        inside = (cross >= 0).all(axis=1) | (cross <= 0).all(axis=1)
        chosen[inside & ~found] = column[inside & ~found]
        found |= inside
    # The curved boundaries have different faceting. A few near-edge
    # centroids can fall outside the donor grid. Use nearest only there.
    if np.mean(~found) > 0.01:
        raise ValueError('Coarse and medium meshes do not overlap as expected')
    return chosen


def centres(mesh, span):
    vertices = np.asarray(mesh['faces'][span], dtype=int)
    return mesh['points'][vertices, :2].mean(axis=1)


def make(source, folder, stamp):
    saved = source / 'processor0' / stamp / 'sailState.dat'
    state = np.loadtxt(saved, ndmin=1)
    if state.shape != (10,) or not np.isfinite(state).all() or abs(state[0]-float(stamp)) > 1e-9:
        raise ValueError('Bad source sail state')
    donor = grid(source, state)
    receiving = grid(folder, state)
    fields = gather(source, stamp, donor)
    cell_map = cell_ids(donor['triangles'], receiving['triangles'])
    patches = receiving['patches']
    patch_map = {}
    for patch, span in patches.items():
        if patch == 'sides':
            continue
        old = donor['patches'][patch]
        tree = cKDTree(centres(donor, old))
        patch_map[patch] = old.start + tree.query(centres(receiving, span))[1]
    owner = receiving['owner']
    ids = {'cell': np.arange(len(cell_map)), 'face': np.arange(1, len(owner)+1)}
    output = folder / stamp
    (output / 'polyMesh').mkdir(parents=True, exist_ok=False)
    for name, (cells, boundary) in fields.items():
        template = (folder / '0' / name).read_text().split('internalField', 1)[0]
        head = template.replace('"0"', f'"{stamp}"')
        faces = np.zeros((len(owner), boundary.shape[1]))
        for patch, indices in patch_map.items():
            if name == 'p' and patch == 'freestream':
                continue
            faces[patches[patch]] = boundary[indices]
        if not np.isfinite(cells).all() or not np.isfinite(faces).all():
            raise ValueError('Incomplete mapped field: ' + name)
        data = head, cells[cell_map], faces
        text = scatter.local_field(name, data, ids, patches, owner, receiving['neighbour'])
        (output / name).write_text(text)
    header = (folder / 'constant/polyMesh/points').read_text().split('}', 1)[0] + '}\n'
    header = header.replace('constant/polyMesh', stamp + '/polyMesh')
    points = scatter.list_text(receiving['points'])
    (output / 'polyMesh/points').write_text(header + points + scatter.FOOTER)
    shutil.copyfile(saved, output / 'sailState.dat')
