# SPDX-License-Identifier: Apache-2.0
"""Split a locally prepared ASCII positive-time seed using newly created native addressing.

Only handles the 2-D uncollated prism decks in this archive. Decomposition of
constant and 0 is left to stock decomposePar. Reused unchanged from the speedup bundle except for the s05 diagonal wall.
"""
from pathlib import Path
import io
import re
import shutil

import numpy as np

from native import read_list

FOOTER = '\n// ************************************************************************* //\n'
WALL_NAMES = {'sleeve', 'clothUpper', 'clothLower', 'hem', 'diagonal'}
FREESTREAM = '(9.49049688569 0.58780242440444 0)'


def patches(path):
    pattern = r'(\w+)\s*\{[^{}]*?nFaces\s+(\d+);\s*startFace\s+(\d+);'
    blocks = re.findall(pattern, path.read_text())
    if not blocks or blocks[0][0] != 'sleeve':
        raise ValueError('Unexpected mesh boundary: ' + str(path))
    return {
        name: slice(int(start), int(start) + int(size))
        for name, size, start in blocks
    }


def values(raw, count, width):
    if raw.startswith('uniform '):
        line = raw[8:].replace('(', ' ').replace(')', ' ')
        return np.tile(np.fromstring(line, sep=' ').reshape(1, width), (count, 1))
    if not raw.startswith('nonuniform'):
        raise ValueError('Unknown list format')
    numbers = raw.split('(', 1)[1].rsplit(')', 1)[0]
    cleaned = numbers.replace('(', ' ').replace(')', ' ')
    return np.fromstring(cleaned, sep=' ').reshape(count, width)


def source_field(path, physical, n_cells, n_faces):
    name = path.name
    raw = path.read_text()
    volume = name in ('U', 'p', 'U_0')
    width = 3 if name.startswith('U') else 1
    n_inner = physical['sleeve'].start
    head, rest = raw.split('internalField', 1)
    body, boundary = rest.split(';', 1)
    interior = values(body.strip(), n_cells if volume else n_inner, width)
    faces = np.zeros((n_faces, width))
    if not volume:
        faces[:n_inner] = interior
    for patch, section in re.findall(r'(\w+)\s*\{([^{}]+)\}', boundary):
        span = physical[patch]
        value = re.search(r'\bvalue\s+([^;]+);', section)
        if value:
            faces[span] = values(value[1].strip(), span.stop - span.start, width)
        elif patch != 'sides' and not (name == 'p' and patch == 'freestream'):
            raise ValueError('Missing patch value for ' + patch)
    if not np.isfinite(faces).all() or not np.isfinite(interior).all():
        raise ValueError('Non-finite input ' + str(path))
    return head, interior, faces


def list_text(arr):
    buffer = io.StringIO()
    fmt = '(%.17g %.17g %.17g)' if arr.shape[1] == 3 else '%.17g'
    np.savetxt(buffer, arr, fmt=fmt)
    return str(len(arr)) + '\n(\n' + buffer.getvalue() + ')'


def field_list(arr):
    kind = 'vector' if arr.shape[1] == 3 else 'scalar'
    return 'nonuniform List<' + kind + '>\n' + list_text(arr) + ';\n'


def local_field(name, decoded, ids, boundary, owners, neighbours):
    head, interior, faces = decoded
    cell, signed_face = ids['cell'], ids['face']
    index = np.abs(signed_face) - 1
    through = name in ('phi', 'meshPhi')
    volume = name in ('U', 'U_0', 'p')
    face_vals = faces[index].copy()
    if through:
        face_vals *= np.sign(signed_face)[:, None]
    n_inner = boundary['sleeve'].start
    values_in = interior[cell] if volume else face_vals[:n_inner]
    body = [head, 'internalField ', field_list(values_in), 'boundaryField\n{\n']
    for patch, span in boundary.items():
        body.append('    ' + patch + '\n    {\n')
        patch_values = face_vals[span]
        if patch.startswith('procBoundary'):
            body.append('        type processor;\n')
            if volume:
                cut = index[span]
                # Positive orientation: this rank owns the former internal face.
                other = np.where(signed_face[span] > 0, neighbours[cut], owners[cut])
                patch_values = interior[other]
        elif patch == 'sides':
            body.append('        type empty;\n')
            patch_values = None
        elif not volume:
            body.append('        type calculated;\n')
        elif name == 'p':
            if patch == 'freestream':
                body.append('        type zeroGradient;\n')
                patch_values = None
            elif patch == 'exit':
                body.append('        type fixedValue;\n')
            elif patch in WALL_NAMES:
                body.append('        type fixedFluxPressure;\n        gradient uniform 0;\n')
            else:
                raise ValueError('Unexpected p patch ' + patch)
        elif patch == 'freestream':
            body.append('        type fixedValue;\n')
        elif patch == 'exit':
            body.append('        type inletOutlet;\n        inletValue uniform ' + FREESTREAM + ';\n')
        elif patch in WALL_NAMES:
            body.append('        type movingWallVelocity;\n')
        else:
            raise ValueError('Unexpected U patch ' + patch)
        if patch_values is not None:
            body.append('        value ' + field_list(patch_values))
        body.append('    }\n')
    body.append('}\n' + FOOTER)
    return ''.join(body)


def distribute(folder, stamp, ranks, full):
    if ranks == 1 or stamp == '0':
        return
    original = folder / stamp
    base = folder / 'constant/polyMesh'
    physical = patches(base / 'boundary')
    owners = read_list(base / 'owner').astype(int).ravel()
    neighbours = read_list(base / 'neighbour').astype(int).ravel()
    n_cells = int(owners.max()) + 1
    pts = read_list(original / 'polyMesh/points')
    point_head = (original / 'polyMesh/points').read_text().split('}', 1)[0] + '}\n'
    names = ['p', 'U']
    if full:
        names.extend(['U_0', 'phi', 'meshPhi', 'Uf', 'Uf_0'])
        data = (original / 'V0').read_text()
        v_head, v_rest = re.split(r'\bvalue\s+', data, maxsplit=1)
        v = values(v_rest.split(';', 1)[0].strip(), n_cells, 1)
    decoded = {
        name: source_field(original / name, physical, n_cells, len(owners))
        for name in names
    }
    cell_hits = np.zeros(n_cells, dtype=int)
    face_hits = np.zeros(len(owners), dtype=int)
    face_copies = np.zeros(len(owners), dtype=int)
    for rank in range(ranks):
        root = folder / ('processor' + str(rank))
        mesh = root / 'constant/polyMesh'
        ids = {
            key: read_list(mesh / (key + 'ProcAddressing')).astype(int).ravel()
            for key in ('point', 'cell', 'face')
        }
        if np.any(ids['face'] == 0):
            raise ValueError('Expected signed one-based face addressing')
        np.add.at(cell_hits, ids['cell'], 1)
        np.add.at(face_hits, np.abs(ids['face']) - 1, np.sign(ids['face']))
        np.add.at(face_copies, np.abs(ids['face']) - 1, 1)
        destination = root / stamp
        destination.mkdir(exist_ok=False)
        (destination / 'polyMesh').mkdir()
        local_pts = pts[ids['point']]
        (destination / 'polyMesh/points').write_text(point_head + list_text(local_pts) + FOOTER)
        boundary = patches(mesh / 'boundary')
        for name, field in decoded.items():
            body = local_field(name, field, ids, boundary, owners, neighbours)
            (destination / name).write_text(body)
        if full:
            (destination / 'V0').write_text(v_head + 'value ' + field_list(v[ids['cell']]) + FOOTER)
            shutil.copytree(original / 'uniform', destination / 'uniform')
        shutil.copyfile(original / 'sailState.dat', destination / 'sailState.dat')
    if not np.all(cell_hits == 1):
        raise ValueError('Not all cells have one owner')
    # Uncut faces occur once. A cut internal face occurs once in each orientation.
    if not np.all(face_hits[len(neighbours):] == 1):
        raise ValueError('Unexpected physical face orientation')
    if not np.isin(face_hits[:len(neighbours)], [0, 1]).all():
        raise ValueError('Unexpected orientation at a processor interface')
    if not np.array_equal(face_copies, np.where(face_hits == 0, 2, 1)):
        raise ValueError('Missing or duplicate face when repartitioning')
