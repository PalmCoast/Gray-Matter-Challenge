"""Build the replay viewer: one static HTML file (three.js) from a finished run.

Shows (Rule 16/17): the hangar, the fixed catwalk scanners, the crane scanner
moving over the object, both MiR250 robots driving their real paths, each
scanner's field of view while it scans, the surveyed reference spheres, every
collision check count and any collision event, and the stitched point cloud.

Inputs: out/run_log.json, out/scan.ply (a thinned sample is embedded), the
hangar STL and the product models in assets/models. It never reads the object
STL. three.js is loaded from a CDN (unpkg), so the page needs internet.

    python viewer/make_viewer.py out            -> out/viewer.html
"""
import base64
import json
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from common.config import load_config, repo_path      # noqa: E402
from common.targets import sphere_centres            # noqa: E402

MAX_CLOUD = 250_000


def _b64(path):
    with open(path, "rb") as f:
        return base64.b64encode(f.read()).decode("ascii")


def _cloud_sample(ply_path, n=MAX_CLOUD):
    with open(ply_path, "rb") as f:
        header = b""
        while not header.endswith(b"end_header\n"):
            header += f.readline()
        props = [l for l in header.decode().splitlines() if l.startswith("property")]
        total = int([l for l in header.decode().splitlines() if l.startswith("element vertex")][0].split()[-1])
        dt = np.dtype([(p.split()[-1], "<f4" if p.split()[1] == "float" else "u1") for p in props])
        a = np.memmap(f, dtype=dt, mode="r", offset=len(header), shape=(total,))
        idx = np.sort(np.random.default_rng(0).choice(total, min(n, total), replace=False)) if total else []
        xyz = np.stack([a["x"][idx], a["y"][idx], a["z"][idx]], 1).astype("<f4")
    return base64.b64encode(xyz.tobytes()).decode("ascii"), int(len(xyz)), total


def crane_park_x(cfg):
    from common import crane_geom
    return crane_geom.park_x(cfg)


def build(out_dir, layout=None):
    cfg = load_config()
    log = json.load(open(os.path.join(out_dir, "run_log.json"), encoding="utf-8"))
    cloud, n_cloud, n_total = _cloud_sample(os.path.join(out_dir, "scan.ply"))
    sc = cfg["scanner_models"]["RTC360"]
    data = dict(
        summary=log["summary"], collisions=log["collisions"], checks=log.get("collision_checks", {}),
        events=log["events"], trace=log.get("trace_true_motion", []), sensors=log.get("sensors", {}),
        spheres=np.round(sphere_centres(cfg), 3).tolist(), sphere_d=cfg["targets"].get("sphere_diameter_m", 0.2),
        keep_range=cfg["planning"]["keep_range_m"], el_up=sc["elevation_upright_deg"],
        el_inv=sc["elevation_inverted_deg"], robot_scanner_z=cfg["mobile_scanners"]["units"][0]["scanner_height_m"],
        n_cloud=n_cloud, n_total=n_total,
        crane_park=crane_park_x(cfg), crane_hist=log.get("crane_bridge_history", []))
    html = TEMPLATE.replace("__DATA__", json.dumps(data, default=float))
    import trimesh
    from common import crane_geom
    h = trimesh.load(repo_path(cfg["hangar_stl"]), force="mesh")
    sv, sf, cv, cf = crane_geom.split(h.vertices, h.faces, crane_geom.park_x(cfg))
    stl_b64 = lambda V, F: base64.b64encode(trimesh.Trimesh(V, F, process=False).export(file_type="stl")).decode("ascii")
    html = html.replace("__HANGAR__", stl_b64(sv, sf))
    html = html.replace("__CRANE__", stl_b64(cv, cf) if len(cf) else "")
    html = html.replace("__MIR__", _b64(os.path.join(ROOT, "assets", "models", "mir250_base_dfki.stl")))
    html = html.replace("__RTC__", _b64(os.path.join(ROOT, "assets", "models", "rtc360_from_datasheet.stl")))
    html = html.replace("__CLOUD__", cloud)
    path = os.path.join(out_dir, "viewer.html")
    with open(path, "w", encoding="utf-8") as f:
        f.write(html)
    return path


TEMPLATE = r"""<!doctype html><html><head><meta charset="utf-8"><title>Hangar Scan replay</title>
<style>body{margin:0;font:13px system-ui,sans-serif;background:#111;color:#ddd;overflow:hidden}
#ui{position:absolute;top:8px;left:8px;width:360px;max-height:96vh;overflow:auto;background:#000a;padding:10px;border-radius:6px}
#bar{position:absolute;bottom:10px;left:380px;right:10px;background:#000a;padding:8px;border-radius:6px;display:flex;gap:8px;align-items:center}
#t{flex:1} h3{margin:4px 0} .bad{color:#f66} .ok{color:#6f6} table{border-collapse:collapse} td{padding:1px 6px}
small{color:#999}</style>
<script type="importmap">{"imports":{"three":"https://unpkg.com/three@0.160.0/build/three.module.js","three/addons/":"https://unpkg.com/three@0.160.0/examples/jsm/"}}</script>
</head><body><div id="ui"></div><div id="bar"><button id="play">Play</button>
<select id="spd"><option>10</option><option selected>60</option><option>240</option></select>x
<input id="t" type="range" min="0" max="1000" value="0"><span id="clock"></span></div>
<script type="module">
import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {STLLoader} from 'three/addons/loaders/STLLoader.js';
const D=__DATA__;
const b64=s=>Uint8Array.from(atob(s),c=>c.charCodeAt(0)).buffer;
const loader=new STLLoader();
const geo=s=>{const g=loader.parse(b64(s));g.computeVertexNormals();return g;};
const scene=new THREE.Scene(); scene.background=new THREE.Color(0x15181d);
const cam=new THREE.PerspectiveCamera(50,innerWidth/innerHeight,0.1,500); cam.up.set(0,0,1); cam.position.set(-70,-80,60);
const ren=new THREE.WebGLRenderer({antialias:true}); ren.setSize(innerWidth,innerHeight); document.body.appendChild(ren.domElement);
const ctl=new OrbitControls(cam,ren.domElement); ctl.target.set(0,0,5);
scene.add(new THREE.HemisphereLight(0xffffff,0x334455,1.2)); const dl=new THREE.DirectionalLight(0xffffff,1.2); dl.position.set(30,-40,80); scene.add(dl);
// hangar: translucent shell + light wireframe
const hg=geo("__HANGAR__");
scene.add(new THREE.Mesh(hg,new THREE.MeshLambertMaterial({color:0x8899aa,transparent:true,opacity:0.12,side:THREE.DoubleSide,depthWrite:false})));
// crane bridge girder: moves along x with the crane (from the run's crane history)
let craneMesh=null; if("__CRANE__".length>10){ craneMesh=new THREE.Mesh(geo("__CRANE__"),new THREE.MeshLambertMaterial({color:0xd9a441,transparent:true,opacity:0.55,side:THREE.DoubleSide})); scene.add(craneMesh); } window.craneMesh=craneMesh;
function craneX(t){ const H=D.crane_hist; if(!H.length) return D.crane_park; let x=H[0][2];
  for(const [t0,t1,a,b] of H){ if(t<t0) break; if(t>=t1) x=b; else { x=a+(t-t0)/Math.max(t1-t0,1e-9)*(b-a); break; } } return x; }
const floor=new THREE.Mesh(new THREE.PlaneGeometry(80,72),new THREE.MeshLambertMaterial({color:0x30343a})); floor.position.z=0.001; scene.add(floor);
// cloud
const cg=new THREE.BufferGeometry(); const cp=new Float32Array(b64("__CLOUD__")); cg.setAttribute('position',new THREE.BufferAttribute(cp,3));
const col=new Float32Array(cp.length); let zmax=0.1; for(let i=2;i<cp.length;i+=3) zmax=Math.max(zmax,cp[i]);
for(let i=0;i<cp.length;i+=3){const c=new THREE.Color().setHSL(0.66-0.66*cp[i+2]/zmax,0.8,0.55); col[i]=c.r;col[i+1]=c.g;col[i+2]=c.b;}
cg.setAttribute('color',new THREE.BufferAttribute(col,3));
const cloud=new THREE.Points(cg,new THREE.PointsMaterial({size:0.04,vertexColors:true})); scene.add(cloud);
// spheres
const sg=new THREE.SphereGeometry(D.sphere_d/2*2.5,10,8), sm=new THREE.MeshLambertMaterial({color:0xffffff});
for(const p of D.spheres){const m=new THREE.Mesh(sg,sm); m.position.set(...p); scene.add(m);}
// products
const rtcG=geo("__RTC__"), mirG=geo("__MIR__");
const rtcM=new THREE.MeshLambertMaterial({color:0xd8d8d8}), mirM=new THREE.MeshLambertMaterial({color:0x7a8590});
const S=1; // real size; use the "bigger models" box to scale up for visibility
function fovDome(kind){ // field of view: dome with the 60 deg blind cone cut out, radius = range we keep
  const r=kind=='mobile'?D.keep_range.mobile:D.keep_range.fixed;
  const g=new THREE.SphereGeometry(r,16,6,0,Math.PI*2,0,Math.PI*150/180); g.rotateX(Math.PI/2);
  const m=new THREE.Mesh(g,new THREE.MeshBasicMaterial({color:kind=='mobile'?0x33ff99:(kind=='crane'?0xffaa33:0x55aaff),wireframe:true,transparent:true,opacity:kind=='fixed'?0.04:0.15,depthWrite:false}));
  m.visible=false; return m;}
const agents={};
for(const [id,s] of Object.entries(D.sensors)){
  const g=new THREE.Group(); const sc=new THREE.Mesh(rtcG,rtcM);
  const dome=fovDome(s.kind);
  if(s.kind=='mobile'){const b=new THREE.Mesh(mirG,mirM); g.add(b); sc.position.z=D.robot_scanner_z; dome.position.z=D.robot_scanner_z;
     const mast=new THREE.Mesh(new THREE.CylinderGeometry(0.03,0.03,D.robot_scanner_z-0.42,8),mirM); mast.rotation.x=Math.PI/2; mast.position.z=(D.robot_scanner_z+0.30)/2-0.06; g.add(mast);}
  if(s.mount=='inverted'){sc.rotation.x=Math.PI; dome.rotation.x=Math.PI;
     const cable=new THREE.Mesh(new THREE.BoxGeometry(0.06,0.06,1.0),rtcM); cable.position.z=0.6; g.add(cable);}
  g.add(sc); g.add(dome); scene.add(g);
  if(s.kind!='mobile') g.position.set(...s.nominal); else g.position.set(s.nominal[0],s.nominal[1],0);
  agents[id]={g,dome,s,moves:D.trace.filter(e=>e.agent==id&&(e.kind=='drive'||e.kind=='crane_move')),scans:D.trace.filter(e=>e.agent==id&&e.kind=='scan')};
  const lbl=document.createElement('div');
}
// planned paths (true driven lines)
for(const e of D.trace) if(e.kind=='drive'||e.kind=='crane_move'){
  const z=e.kind=='drive'?0.05:D.sensors[e.agent].nominal[2]+0.3;
  const g=new THREE.BufferGeometry().setFromPoints(e.path.map(p=>new THREE.Vector3(p[0],p[1],z)));
  scene.add(new THREE.Line(g,new THREE.LineBasicMaterial({color:({AMR_A:0x33ff99,AMR_B:0xff66cc,AMR_C:0x66ccff,AMR_D:0xffff66}[e.agent]||0xffaa33),transparent:true,opacity:0.5})));}
// collision markers
const colMarks=D.collisions.map(c=>{const m=new THREE.Mesh(new THREE.SphereGeometry(0.6,12,8),new THREE.MeshBasicMaterial({color:0xff2222})); m.position.set(...c.where); m.visible=false; scene.add(m); return [c,m];});
const T1=Math.max(1,...D.trace.map(e=>e.t1));
function posOnPath(path,f){let L=0;const seg=[];for(let i=1;i<path.length;i++){const d=Math.hypot(path[i][0]-path[i-1][0],path[i][1]-path[i-1][1]);seg.push(d);L+=d;}
  let want=f*L; for(let i=0;i<seg.length;i++){ if(want<=seg[i]||i==seg.length-1){const u=seg[i]?Math.min(1,want/seg[i]):1; const a=path[i],b=path[i+1];
     return [a[0]+u*(b[0]-a[0]),a[1]+u*(b[1]-a[1]),Math.atan2(b[1]-a[1],b[0]-a[0])];} want-=seg[i];} return [path[0][0],path[0][1],0];}
function update(t){
  for(const [id,a] of Object.entries(agents)){
    let p=null;
    for(const e of a.moves){ if(t>=e.t0){ const f=e.t1>e.t0?Math.min(1,(t-e.t0)/(e.t1-e.t0)):1; p=posOnPath(e.path,f);} }
    if(p){ a.g.position.x=p[0]; a.g.position.y=p[1]; if(a.s.kind=='mobile') a.g.rotation.z=p[2]; }
    a.dome.visible=document.getElementById('fov').checked&&a.scans.some(e=>t>=e.t0&&t<e.t1);
  }
  if(craneMesh) craneMesh.position.x=craneX(t)-D.crane_park;
  for(const [c,m] of colMarks) m.visible=t>=c.time_s;
  const mm=Math.floor(t/60), ss=Math.floor(t%60); document.getElementById('clock').textContent=mm+':'+String(ss).padStart(2,'0')+' / '+Math.floor(T1/60)+' min (simulated)';
}
const sm_=D.summary, sc_=sm_.scores_eval_only||{};
document.getElementById('ui').innerHTML=
 '<h3>Hangar Scan replay</h3><small>Simulated run, true motion. Models: MiR250 base mesh from DFKI-NI/mir_robot (BSD-3-Clause); RTC360 modelled from the Leica datasheet.</small>'+
 '<table><tr><td>Object</td><td>'+sm_.object+'</td></tr><tr><td>Layout</td><td>'+(sm_.layout||'')+' ('+(sm_.rtc360_count||'')+' RTC360)</td></tr>'+
 '<tr><td>Simulated time</td><td>'+sm_.simulated_time_to_full_scan_min+' min</td></tr><tr><td>Coverage 3/10/100 mm</td><td>'+sc_.coverage_3mm_pct+' / '+sc_.coverage_10mm_pct+' / '+sc_.coverage_100mm_pct+' %</td></tr>'+
 '<tr><td>Pose error (eval)</td><td>'+JSON.stringify(sm_.pose_error_mm_eval_only)+' mm</td></tr><tr><td>Points</td><td>'+sm_.output_points.toLocaleString()+' (showing '+D.n_cloud.toLocaleString()+')</td></tr></table>'+
 '<h3>Collision checks</h3><table>'+Object.entries(D.checks).map(([k,v])=>'<tr><td>'+k+'</td><td>'+v.toLocaleString()+'</td></tr>').join('')+'</table>'+
 '<p class="'+(D.collisions.length?'bad':'ok')+'">'+D.collisions.length+' collision events</p>'+D.collisions.map(c=>'<div class=bad>t='+c.time_s+'s '+c.who+' vs '+c.with+': '+c.note+'</div>').join('')+
 '<h3>Events</h3>'+(D.events.length?D.events.map(e=>'<div>'+JSON.stringify(e)+'</div>').join(''):'<small>none (no skipped stops, no charging needed)</small>')+
 '<h3>Show</h3><label><input type=checkbox id=cb checked> point cloud</label> <label><input type=checkbox id=big> bigger product models (x8)</label> <label><input type=checkbox id=fov checked> fields of view</label>'+
 '<p><small>Gold beam = crane bridge (moves with the crane). Blue domes = catwalk scanners, orange = crane scanner, green = robot scanners, drawn while that scanner is scanning, radius = range we keep. White balls = surveyed reference spheres (drawn 2.5x).</small></p>';
document.getElementById('cb').onchange=e=>cloud.visible=e.target.checked;
document.getElementById('big').onchange=e=>{for(const a of Object.values(agents)) for(const c of a.g.children) if(c.geometry===rtcG||c.geometry===mirG) c.scale.setScalar(e.target.checked?8:1);};
let t=0, playing=false, last=performance.now();
const slider=document.getElementById('t'); slider.oninput=()=>{t=slider.value/1000*T1; update(t);};
document.getElementById('play').onclick=e=>{playing=!playing; e.target.textContent=playing?'Pause':'Play';};
addEventListener('resize',()=>{cam.aspect=innerWidth/innerHeight;cam.updateProjectionMatrix();ren.setSize(innerWidth,innerHeight);});
update(0);
setInterval(()=>{const now=performance.now(); if(playing){t+=(now-last)/1000*Number(document.getElementById('spd').value); if(t>T1){t=T1;playing=false;} slider.value=t/T1*1000; update(t);} last=now; ctl.update(); ren.render(scene,cam);},1000/20);
</script></body></html>"""

if __name__ == "__main__":
    print(build(sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "out")))
