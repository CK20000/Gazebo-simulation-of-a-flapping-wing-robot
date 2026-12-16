# SPDX-License-Identifier: Apache-2.0
"""Offline helpers for reading 2-D single-layer OpenFOAM meshes."""
import re
import numpy as np


def list_body(text):
    match = re.search(r'\n\s*(\d+)\s*\n\s*\(\s*\n', text)
    if not match:
        raise ValueError('No ASCII list')
    count = int(match[1])
    return count, text[match.end():]


def read_points(path):
    count, body = list_body(path.read_text())
    data = body.split('\n)')[0].replace('(', ' ').replace(')', ' ')
    return np.fromstring(data, sep=' ').reshape(count, 3)


def read_labels(path):
    count, body = list_body(path.read_text())
    return np.fromstring(body.split(')')[0], sep=' ').astype(int)[:count]


def read_faces(path):
    count, body = list_body(path.read_text())
    faces = [list(map(int, f.split())) for f in re.findall(r'\d+\(([^()]*)\)', body)]
    if len(faces) != count:
        raise ValueError('Face count mismatch')
    return faces


def read_boundary(path):
    text = path.read_text()
    found = re.findall(r'(\w+)\s*\{[^{}]*?type\s+(\w+);[^{}]*?nFaces\s+(\d+);\s*startFace\s+(\d+);', text)
    return {name: (kind, int(start), int(size)) for name, kind, size, start in found}


def load_mesh(folder):
    base = folder / 'constant/polyMesh'
    mesh = dict(points=read_points(base / 'points'), faces=read_faces(base / 'faces'),
                owner=read_labels(base / 'owner'), neighbour=read_labels(base / 'neighbour'),
                boundary=read_boundary(base / 'boundary'))
    mesh['n_cells'] = int(mesh['owner'].max()) + 1
    return mesh


def cell_triangles(mesh):
    """Each prism cell: its three vertex ids on the lower empty plane (z minimum)."""
    pts = mesh['points']
    zmin = pts[:, 2].min()
    kind, start, size = mesh['boundary']['sides']
    tri = {}
    for f in range(start, start + size):
        face = mesh['faces'][f]
        if len(face) == 3 and abs(pts[face, 2] - zmin).max() < 1e-12:
            tri[int(mesh['owner'][f])] = face
    if len(tri) != mesh['n_cells']:
        raise ValueError('Not every cell has one lower triangle')
    return np.array([tri[c] for c in range(mesh['n_cells'])])


def signed_area(pts2, tri):
    a, b, c = pts2[tri[:, 0]], pts2[tri[:, 1]], pts2[tri[:, 2]]
    return 0.5 * ((b - a)[:, 0] * (c - a)[:, 1] - (b - a)[:, 1] * (c - a)[:, 0])

# quality(), boundary_skewness() and ring_points() are defined in the preparation session log.
