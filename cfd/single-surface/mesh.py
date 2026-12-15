# SPDX-License-Identifier: Apache-2.0
"""Single-ply, open-bottom OML. SI; no flow or structural execution."""
from collections import Counter, defaultdict
from pathlib import Path
import math
import json

import numpy as np
from scipy.spatial import Delaunay, cKDTree
from scipy.optimize import brentq

from flap import foam_header, put, kinematics, GRIDS


def height(s, section):
    return section['spar_radius_m'] + 4*section['rise_m']*s*(1-s)


def cross2(a, b):
    return a[..., 0]*b[..., 1] - a[..., 1]*b[..., 0]


def walls(section, cloth, factor):
    length = section['run_m']
    radius = section['sleeve_radius_m']
    t = cloth['thickness_m']
    join = brentq(lambda x:x*x + height(x/length,section)**2-radius**2,0.,radius,xtol=1e-16)
    phi = math.acos(join/radius)
    nose_step = 0.000115*factor
    nwrap = math.ceil(radius*(phi+1.5*math.pi)/nose_step)
    angles = np.linspace(math.pi/2,phi+2*math.pi,nwrap+1)
    ring = np.column_stack((radius*np.cos(angles),radius*np.sin(angles)))
    ring[0] = [0.,radius]
    ring[-1] = [join,height(join/length,section)]
    # Coincident chordwise sampling on the two physical faces resolves the
    # 0.10 mm ply, without adding a fictitious second skin under the frame.
    xlist = [join]
    while True:
        x = xlist[-1]
        local = min(0.00072,0.000112+0.13*(x-join),0.000112+0.13*(length-x))*factor
        if x+1.60*local >= length:
            xlist.append(length)
            break
        xlist.append(x+local)
    x = np.asarray(xlist)
    y = height(x/length,section)
    lower = np.column_stack([x,y])
    nose_x = np.linspace(0,join,1+max(3,round(join/(0.00013*factor))))[:-1]
    x_top = np.r_[nose_x,x]
    upper = np.column_stack((x_top,height(x_top/length,section)+t))
    # A CCW solid: open underneath the only fabric, wet on both its faces.
    body = np.vstack((ring[:-1], lower, upper[:0:-1]))
    tags = ['sleeve']*nwrap+['clothLower']*(len(lower)-1)+['hem']+['clothUpper']*(len(upper)-1)
    assert len(body)==len(tags)
    pieces=[(body,tags)]
    dia=section['diagonal_mm']
    if dia:
        radii = np.asarray(dia['oblique_cut_axes_mm'])*0.0005
        centre = np.asarray(dia['center_xi_z_mm'])*0.001
        n=max(28, int(math.ceil(2*math.pi*max(radii)/(factor*0.00019))))
        th = np.arange(n)*2*np.pi/n
        rod = centre + radii*np.column_stack((np.cos(th),np.sin(th)))
        pieces.append((rod,['diagonal']*n))
    return pieces, join


def inside(poly,xy):
    # Streaming ray test; bounding boxes keep point work local.
    mask=np.all((xy>=poly.min(0)) & (xy<=poly.max(0)),axis=1)
    indices = np.flatnonzero(mask)
    x,y=xy[indices].T
    hit=np.zeros(len(indices),dtype=bool)
    for a,b in zip(poly,np.roll(poly,-1,axis=0)):
        if a[1]==b[1]:
            continue
        selected=(a[1]>y)!=(b[1]>y)
        hit ^= selected & (x<(b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0])
    mask[indices]=hit
    return mask


def background(section, contours, factor, far):
    # A deterministic graded triangular lattice with local wall spacing.
    chord=section['chord_m']
    centre=np.array([0.5*chord,0.])
    extent=far*chord
    body=np.vstack([c for c,tags in contours])
    step=np.hstack([np.minimum(np.linalg.norm(p-np.roll(p,-1,axis=0),axis=1),
                               np.linalg.norm(p-np.roll(p,1,axis=0),axis=1)) for p,_ in contours])
    nouter = int(math.ceil(76/factor))
    angle=2*np.pi*np.arange(nouter)/nouter
    ring=centre+extent*np.column_stack((np.cos(angle),np.sin(angle)))
    outer=['exit' if np.cos(a+math.pi/nouter)>math.cos(math.radians(50)) else 'freestream' for a in angle]
    points=np.vstack((body,ring))
    tags={}
    offset=0
    for p,names in contours+[(ring,outer)]:
        for i,name in enumerate(names):
            j=(i+1)%len(names)
            tags[tuple(sorted((offset+i,offset+j)))]=name
        offset+=len(names)
    fixed=offset
    tree=cKDTree(body)
    org=points.copy()
    base=0.000072*factor
    low=body.min(axis=0)
    high=body.max(axis=0)
    levels=[]
    length=base
    while length<extent*.105:
        levels.append(length)
        length*=1.32
    outerStep=extent*2*np.pi/nouter
    for step0 in levels:
        # Bound a layer by its largest possible distance. At the smallest
        # scales only tip, tube, and diagonal need near-isotropic cells.
        margin=min(2.2*extent,8.*step0/factor)
        if step0<0.00042*factor:
            regions=[(np.array([0.,0.]),np.array([0.,0.])),
                     (np.array([section['run_m'],section['spar_radius_m']]),
                      np.array([section['run_m'],section['spar_radius_m']]))]
            if section['diagonal_mm']:
                c=np.array(section['diagonal_mm']['center_xi_z_mm'])*0.001
                regions.append((c,c))
            regions=[(a-0.0045,b+0.0045) for a,b in regions]
        else:
            regions=[(low,high)]
        chunks=[]
        for a,b in regions:
            xs = np.arange(a[0]-margin,b[0]+margin,step0)
            ys = np.arange(a[1]-margin,b[1]+margin,step0*math.sqrt(3.)/2.)
            gx,gy = np.meshgrid(xs,ys)
            gx[::2]+=0.5*step0
            test=np.column_stack((gx.ravel(),gy.ravel()))
            delta,near=tree.query(test)
            desired=step[near]+0.21*factor*delta
            outside=np.linalg.norm(test-centre,axis=1)<(extent-0.70*outerStep)
            keep=outside & (desired<step0*1.28) & (desired>step0*0.66)
            keep &= (delta > 0.95*step[near])
            sample=test[keep]
            for poly,t in contours:
                sample=sample[~inside(poly,sample)]
            if len(sample):
                chunks.append(sample)
        if not chunks:
            continue
        sample=np.vstack(chunks)
        dist,_=cKDTree(points).query(sample)
        take=sample[dist>0.73*step0]
        if len(chunks)>1 and len(take):
            close=cKDTree(take).query_pairs(.72*step0)
            if close:
                take=np.delete(take,list({b for a,b in close}),axis=0)
        points=np.vstack([points,take])
    return points,tags,fixed


def triangles(points, contours, tags):
    cells=Delaunay(points).simplices.copy()
    mid=points[cells].mean(axis=1)
    keep=np.ones(len(cells),dtype=bool)
    for shape,_ in contours:
        keep &= ~inside(shape,mid)
    cells=cells[keep]
    halves=np.vstack((cells[:,[0,1]],cells[:,[1,2]],cells[:,[2,0]]))
    edges,counts=np.unique(np.sort(halves,axis=1),return_counts=True,axis=0)
    found={tuple(e) for e in edges[counts==1]}
    missing=set(tags)-found
    extra=found-set(tags)
    if missing or extra:
        raise ValueError(f'Unresolved skin/rod contour: missing {len(missing)} edges {sorted(missing)[:8]}, unexpected {len(extra)}')
    if len(np.unique(cells))!=len(points):
        raise ValueError('Orphan point')
    return cells,edges


def split_wall_corners(vertices, cells, tags):
    """Give each acute fluid corner two independent internal flux directions."""
    adjacency = defaultdict(list)
    for i, triangle in enumerate(cells.tolist()):
        for p, q in zip(triangle, triangle[1:] + triangle[:1]):
            adjacency[tuple(sorted((p,q)))].append(i)
    fixes = []
    for i, triangle in enumerate(cells.tolist()):
        internal = []
        for p, q in zip(triangle, triangle[1:] + triangle[:1]):
            key = tuple(sorted((p,q)))
            if key not in tags:
                internal.append(key)
        if len(internal) == 1:
            fixes.append(internal[0])
    new_points = vertices.tolist()
    updated = cells.tolist()
    for key in sorted(set(fixes)):
        pair = adjacency[key]
        if len(pair) != 2:
            raise ValueError('Corner does not have a conformal neighbour')
        v = len(new_points)
        new_points.append(vertices[list(key)].mean(axis=0).tolist())
        for idx in pair:
            triangle = updated[idx]
            for j in range(3):
                p, q, other = triangle[j:]+triangle[:j]
                if tuple(sorted((p,q))) == key:
                    updated[idx] = [p,v,other]
                    updated.append([v,q,other])
                    break
            else:
                raise ValueError('Adjacent wall-tip fixes conflict')
    return np.asarray(new_points), np.asarray(updated,dtype=int)


def geometry(section, material, level, far=16):
    factor=GRIDS[level]
    contours,join=walls(section,material,factor)
    vertices,tags,count=background(section,contours,factor,far)
    for sweep in range(5):
        cells,edges=triangles(vertices,contours,tags)
        if sweep==4:
            break
        a=np.hstack((edges[:,0],edges[:,1]))
        b=np.hstack((edges[:,1],edges[:,0]))
        xyz=np.column_stack([np.bincount(a,weights=vertices[b,j])/np.bincount(a) for j in (0,1)])
        vertices[count:]=.55*vertices[count:]+.45*xyz[count:]
    vertices,cells = split_wall_corners(vertices,cells,tags)
    return vertices,cells,tags,count,join


def write_mesh(folder, d, section, level, depth, far=16.):
    xy,cells,labels,nfix,join = geometry(section,d['fabric'],level,far)
    theta = float(kinematics(d,section,0.)[3])
    c,s=math.cos(theta),math.sin(theta)
    active=xy@np.array([[c,-s],[s,c]])
    nz=len(active)
    points=[f'({x:.15g} {y:.15g} {z:.15g})' for z in (-depth/2,depth/2) for x,y in active]
    patches={name:[] for name in ('sleeve','clothUpper','clothLower','hem','diagonal','freestream','exit','sides')}
    pairs={}
    internal=[]
    for owner,(a,b,c0) in enumerate(cells.tolist()):
        for i,j in ((a,b),(b,c0),(c0,a)):
            key=(min(i,j),max(i,j))
            face=(i,j,j+nz,i+nz)
            if key in labels:
                patches[labels[key]].append((owner,face))
            elif key in pairs:
                prev,f=pairs.pop(key)
                internal.append((prev,owner,f))
            else:
                pairs[key]=(owner,face)
        patches['sides'].extend([(owner,(c0,b,a)),(owner,(a+nz,b+nz,c0+nz))])
    assert not pairs
    internal.sort()
    owners=[x[0] for x in internal]
    neighbours=[x[1] for x in internal]
    faces=[x[2] for x in internal]
    boundaries=[]
    patch_sizes={}
    for tag,group in patches.items():
        if not group:
            continue
        patch_sizes[tag]=len(group)
        kind='empty' if tag=='sides' else 'patch' if tag in ('exit','freestream') else 'wall'
        boundaries.append(f'    {tag}\n    {{\n        type {kind};\n        nFaces {len(group)};\n'
                          f'        startFace {len(faces)};\n    }}')
        for owner,face in group:
            owners.append(owner)
            faces.append(face)

    def listing(name,kind,values):
        header=foam_header(name,kind,'constant/polyMesh')
        put(folder/name,header+str(len(values))+'\n(\n'+'\n'.join(values)+'\n)\n')

    listing('points','vectorField',points)
    listing('faces','faceList',[str(len(f))+'('+' '.join(map(str,f))+')' for f in faces])
    listing('owner','labelList',list(map(str,owners)))
    listing('neighbour','labelList',list(map(str,neighbours)))
    listing('boundary','polyBoundaryMesh',boundaries)
    return dict(cells=len(cells),points=len(points),patch_sizes=patch_sizes,
                sleeve_join_m=join,n_boundary=nfix,n_plane=nz,
                n_sleeve=patch_sizes['sleeve'],outer_radius_c=far)
