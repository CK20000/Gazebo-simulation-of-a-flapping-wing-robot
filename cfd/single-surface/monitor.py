#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Read-only loopback display for the new single-surface study. No solver controls."""
import argparse
from functools import lru_cache
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import re
from threading import Thread
import time

HERE = Path(__file__).resolve().parent
if (HERE/'live/cases').is_dir():
    HERE = HERE/'live'
PROGRESS = HERE / 'progress.json'
CASE = re.compile(r's(?:05|09|11)(?:[-_][A-Za-z0-9]+)*')
NUMBER = re.compile(r'(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][-+]?\d+)?')


def local(path):
    actual = path.resolve()
    if HERE not in actual.parents:
        raise ValueError('Not a project file')
    return actual


def status():
    if not PROGRESS.is_file():
        return dict(stage='Prepared · not running',case='s09-coarse',age_s=None)
    path = local(PROGRESS)
    data = json.loads(path.read_bytes())
    if not isinstance(data,dict):
        raise ValueError('Status not ready')
    return dict(
        stage=data.get('stage','Pending'),case=data.get('case'),
        beat=data.get('beat'),steps=data.get('steps'),time_s=data.get('time_s'),
        co=data.get('Co'),target=(data.get('settings') or {}).get('maxCo'),
        outer=(data.get('settings') or {}).get('outer'),ranks=data.get('ranks'),
        hem=data.get('hem_mm'),bow=data.get('bow_mm'),fsi=data.get('fsi_um'),
        updated=data.get('utc'),age_s=max(0,round(time.time()-path.stat().st_mtime))
    )


def foam_list(text):
    count = re.search(r'\n\s*(\d+)\s*\n\s*\(\s*\n',text)
    if not count:
        raise ValueError('Waiting for an ASCII OpenFOAM list')
    return int(count[1]),text[count.end():].split('\n)')[0]


def points(file):
    size,body = foam_list(local(file).read_text(encoding='ascii'))
    rows = [tuple(map(float,p.split())) for p in re.findall(r'\(([^()]+)\)',body)]
    if len(rows)!=size or any(len(p)!=3 or not all(math.isfinite(v) for v in p) for p in rows):
        raise ValueError('Incomplete point array')
    return rows


def mesh_stamp(base,limit,nranks):
    # Single-layer 2-D cases: show at most the last complete native write.
    rank_folders = [p for p in base.glob('processor*') if re.fullmatch(r'processor\d+',p.name)]
    parallel = bool(rank_folders)
    if parallel and nranks and len(rank_folders)!=nranks:
        rank_folders = []
        parallel = False
    folders = rank_folders or [base]
    possible = []
    for sub in folders[0].iterdir():
        if not NUMBER.fullmatch(sub.name):
            continue
        t = float(sub.name)
        if 0<t<=limit+1e-10:
            possible.append((t,sub.name))
    for t,stamp in sorted(possible,reverse=True):
        if all(local(p / stamp / 'polyMesh/points').is_file() for p in folders):
            return stamp,tuple(folders) if parallel else ()
    return 'constant',()


def global_points(base,stamp,parts):
    if not parts:
        return points(base / stamp / 'polyMesh/points')
    result = [None]*len(points(base/'constant/polyMesh/points'))
    for p in parts:
        mapping=local(p/'constant/polyMesh/pointProcAddressing')
        n,body=foam_list(mapping.read_text(encoding='ascii'))
        indices=[int(entry) for entry in body.split()]
        rows=points(p/stamp/'polyMesh/points')
        if len(rows)!=len(indices) or len(indices)!=n:
            raise ValueError('Waiting for all MPI point arrays')
        for i,xyz in zip(indices,rows):
            if not 0<=i<len(result):
                raise ValueError('Unrecognized addressing')
            if result[i] is not None and math.dist(result[i],xyz)>1e-7:
                raise ValueError('Waiting for a consistent mesh write')
            result[i]=xyz
    if None in result:
        raise ValueError('Partitioned mesh is not complete')
    return result


@lru_cache(maxsize=2)
def geometry(base,stamp,parts,revision):
    pts = global_points(base,stamp,parts)
    boundary=local(base/'constant/polyMesh/boundary').read_text(encoding='ascii')
    wall_faces=set()
    for block in re.findall(r'\{([^{}]*)\}',boundary,re.S):
        if not re.search(r'\btype\s+wall\s*;',block):
            continue
        start=int(re.search(r'\bstartFace\s+(\d+)',block)[1])
        size=int(re.search(r'\bnFaces\s+(\d+)',block)[1])
        wall_faces.update(range(start,start+size))
    n,body=foam_list(local(base/'constant/polyMesh/faces').read_text(encoding='ascii'))
    polys=re.findall(r'\d+\s*\(([^()]+)\)',body)
    if not polys or len(polys)!=n:
        raise ValueError('Incomplete ASCII face list')
    zmin=min(p[2] for p in pts)
    edges={}
    for index,poly in enumerate(polys):
        face=list(map(int,poly.split()))
        for i,j in zip(face,face[1:]+face[:1]):
            if max(pts[i][2],pts[j][2])-zmin>1e-8:
                continue
            key=tuple(sorted((i,j)))
            edges[key]=edges.get(key,False) or index in wall_faces
    if not edges:
        raise ValueError('No planar edges')
    lines=[[],[]]
    for (i,j),wall in edges.items():
        lines[int(wall)].append([round(v*1000,6) for v in (*pts[i][:2],*pts[j][:2])])
    return dict(mesh=lines,stamp=stamp,revision=revision)


def current_mesh(info):
    name=info.get('case')
    if not name or not CASE.fullmatch(name):
        return dict(message='No current case. Only new, checked-in project geometry will be shown.')
    base=local(HERE/'cases'/name)
    static=local(base/'constant/polyMesh')
    if not (static/'faces').is_file():
        return dict(message='Waiting for the current case mesh.')
    latest = info.get('time_s')
    if latest is None and (base/'state.json').exists():
        latest = json.loads(local(base/'state.json').read_bytes()).get('t')
    stamp,parts=mesh_stamp(base,float(latest or 0),info.get('ranks'))
    files=[static/'faces',static/'boundary',static/'points']
    if stamp!='constant':
        files.extend(p/stamp/'polyMesh/points' for p in (parts or (base,)))
    token=f'{name}:{stamp}:'+str(max(local(f).stat().st_mtime_ns for f in files))
    return geometry(base,stamp,parts,token)


HTML = """<!doctype html><html lang="en"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>bird3 · sail monitor</title>
<style>
:root{color-scheme:light;font:16px/1.5 system-ui,sans-serif;color:#183141;background:#f1f5f8}
body{max-width:1120px;margin:32px auto;padding:0 20px}header,.row{display:flex;justify-content:space-between;align-items:center;gap:12px;flex-wrap:wrap}
h1{font-size:clamp(23px,3vw,32px);margin:0}h2{font-size:17px;margin:0}small,footer{color:#536a7b}
#stage{border:1px solid #94bfb5;border-radius:20px;background:#e4f4ef;color:#11635b;padding:5px 14px;font-size:14px;font-weight:650}
#stage.hold{background:#fff3d7;border-color:#efd192;color:#80521b}section,article{background:white;border:1px solid #dce6eb;border-radius:14px;padding:18px}
#stats{display:grid;grid-template-columns:repeat(auto-fit,minmax(134px,1fr));gap:10px;margin:22px 0 14px}
strong{display:block;font-size:22px;font-variant-numeric:tabular-nums}button{border-radius:6px;color:#19534d;background:#edf7f5;border:1px solid #a0c2bb;padding:6px 12px;cursor:pointer}
canvas{display:block;width:100%;height:min(49vh,490px);min-height:200px;background:#f7fafb;margin:16px 0}
footer{font-size:14px;margin:14px 0}#note{font-size:14px}#caption{font-size:14px;color:#32566b}
</style></head><body><header><div><small>bird3 &nbsp; / &nbsp; CFD &nbsp; / &nbsp; Read only</small>
<h1>Single-surface sail</h1></div><div id="stage" class="hold">Waiting</div></header>
<div id="stats"></div><section><div class="row"><h2>Current case mesh</h2>
<button id="mode" type="button">Show whole domain</button></div><canvas id="grid"></canvas>
<div class="row"><span id="caption"></span><small>Blue: mesh &nbsp; · &nbsp; Orange: solid boundaries</small></div></section>
<footer><div id="note"></div><div>Refresh every 4 s · This page cannot launch or control OpenFOAM.</div></footer>
<script>
const el=id=>document.getElementById(id);
const fmt=(x,d=2)=>Number.isFinite(x)?x.toFixed(d):'—';
let latest={}, near=true;
function draw(){
 const view=el('grid'), ctx=view.getContext('2d'), ratio=window.devicePixelRatio||1;
 const w=view.clientWidth,h=view.clientHeight;
 view.width=w*ratio;view.height=h*ratio;ctx.scale(ratio,ratio);
 if(!latest.mesh){
  ctx.fillStyle='#405c72';ctx.font='16px system-ui';ctx.textAlign='center';
  ctx.fillText('No mesh available',w/2,h/2);el('caption').textContent=latest.message||'Waiting for mesh';return;
 }
 const [inner,wall]=latest.mesh;
 let x0=Infinity,y0=Infinity,x1=-Infinity,y1=-Infinity;
 for(const [a,b,c,d] of near&&wall.length?wall:inner.concat(wall)){
  x0=Math.min(x0,a,c);x1=Math.max(x1,a,c);y0=Math.min(y0,b,d);y1=Math.max(y1,b,d);
 }
 const s=.84*Math.min(w/Math.max(x1-x0,1e-8),h/Math.max(y1-y0,1e-8));
 const x=a=>w/2+s*(a-(x0+x1)/2), y=b=>h/2-s*(b-(y0+y1)/2);
 for(const [lines,col,width] of [[inner,'#628ca8',.62],[wall,'#bc4b12',2.3]]){
   ctx.beginPath();ctx.lineWidth=width;ctx.strokeStyle=col;
   for(const [a,b,c,d] of lines){ctx.moveTo(x(a),y(b));ctx.lineTo(x(c),y(d))}ctx.stroke();
 }
 el('caption').textContent=(latest.stamp==='constant'?'Initial mesh, not a deformed frame':'Written geometry at '+latest.stamp+' s')+' · width '+fmt(w/s,1)+' mm';
}
async function refresh(){
 try{
  const reply=await fetch('/status',{cache:'no-store'});
  if(!reply.ok)throw Error('Waiting for a consistent file');
  const data=await reply.json(), p=data.progress;
  const stale=Number.isFinite(p.age_s)&&p.age_s>120&&p.stage==='solving';
  el('stage').className=(!p.case||stale||p.stage==='stopped')?'hold':'';
  el('stage').textContent=stale?'Update overdue':p.stage;
  const list=[['Case',p.case||'—'],['Elapsed beats',fmt(p.beat,4)],['Step',p.steps??'—'],['Flow time (s)',fmt(p.time_s,6)],['Co / limit',fmt(p.co)+' / '+fmt(p.target,1)],['Outer sweeps',p.outer??'—'],
  ['Hem (mm)',fmt(p.hem,3)],['Bow mode (mm)',fmt(p.bow,3)],['Correction (µm)',fmt(p.fsi,3)]];
  el('stats').replaceChildren(...list.map(([k,v])=>{
    const card=document.createElement('article'),a=document.createElement('small'),b=document.createElement('strong');
    a.textContent=k;b.textContent=v;card.append(a,b);return card;
  }));
  el('note').textContent=p.updated?'Latest solver record: '+p.updated:'Pre-run view: middle section, coarse grid. No time step has been taken.';
  latest=data.geometry;draw();
 }catch(err){el('stage').textContent='No fresh update';el('stage').className='hold';el('note').textContent='Status unavailable. A previous frame may still be visible.';}
 finally{setTimeout(refresh,4000)}
}
el('mode').onclick=()=>{near=!near;el('mode').textContent=near?'Show whole domain':'Focus on walls';draw()};
window.addEventListener('resize',draw);refresh();
</script></body></html>"""


class Viewer(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def do_GET(self):
        if self.path == '/':
            output = HTML.encode('utf8')
            mime = 'text/html; charset=utf-8'
        elif self.path == '/status':
            try:
                info = status()
                try:
                    mesh = current_mesh(info)
                except (OSError,ValueError,IndexError,AttributeError,TypeError):
                    mesh = dict(message='Waiting for a complete native mesh write.')
                output = json.dumps(dict(progress=info,geometry=mesh),allow_nan=False).encode('utf8')
            except (OSError,ValueError,AttributeError):
                self.send_error(503)
                return
            mime = 'application/json'
        else:
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header('Content-Type',mime)
        self.send_header('Cache-Control','no-store')
        self.send_header('Content-Length',str(len(output)))
        self.end_headers()
        self.wfile.write(output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port',type=int,default=0)
    args=parser.parse_args()
    with ThreadingHTTPServer(('127.0.0.1',args.port),Viewer) as server:
        print(f'Open http://127.0.0.1:{server.server_port}/   (Ctrl+C closes only this viewer)',flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__=='__main__':
    main()
