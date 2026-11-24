#!/usr/bin/env python
"""Write web/puma_model.html: one file, opened by double-clicking. No server.

The arm's parts, colours, shapes and local transforms come from python/puma_sim/viewer.py.
The page adds the key, the keybox, the 400 mm workspace and the obstacles, which you edit in the page.

Run from the repo root after any change to parts.py or viewer.py:
    PYTHONPATH="python;bindings_build" python tools/export_page.py
"""
import json
import pathlib

import numpy as np
import puma_core as pc
import puma_sim.viewer as V

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCENE = ROOT / "scenes" / "measured_scene.yaml"
OUT = ROOT / "web" / "puma_model.html"
CHECK_Q = [0.6, 0.4, -0.5, 0.3, 0.2, 1.0]
HOME_DEG = [0, 90, -90, 0, 17, 0]
HIDDEN = ("capsules/", "links/", "joints/")


class _Node:
    def __init__(self, store, name):
        self._store, self._name = store, name

    def _entry(self):
        return self._store.setdefault(self._name, {})

    def set_object(self, geom, mat=None):
        e = self._entry()
        e["geom"], e["mat"] = geom, mat

    def set_transform(self, M):
        self._entry()["tf"] = np.array(M, dtype=float)

    def set_property(self, key, value):
        pass


class _Recorder:
    def __init__(self):
        self.store = {}

    def __getitem__(self, name):
        return _Node(self.store, name)

    def delete(self):
        self.store.clear()

    def open(self):
        pass


class _Stand:
    def __init__(self, rec):
        self._rec = rec

    def Visualizer(self):
        return self._rec


def geom_json(geom):
    kind = type(geom).__name__
    if kind == "TriangularMeshGeometry":
        return {"kind": "mesh", "vertices": np.asarray(geom.vertices).tolist(),
                "faces": np.asarray(geom.faces).tolist()}
    if kind == "Cylinder":
        return {"kind": "cylinder", "height": float(geom.height), "radiusTop": float(geom.radiusTop),
                "radiusBottom": float(geom.radiusBottom), "radialSegments": int(geom.radialSegments)}
    if kind == "Box":
        return {"kind": "box", "lengths": [float(x) for x in geom.lengths]}
    if kind == "Sphere":
        return {"kind": "sphere", "radius": float(geom.radius)}
    raise ValueError(f"unsupported geometry type {kind}")


def frame_key(name):
    if name.startswith(("joint1/", "obstacles/")):
        return "world"
    if name.startswith("link2/"):
        return "link2"
    for k in ("joint3", "joint4", "joint5", "joint6", "joint7"):
        if name.startswith(k + "/"):
            return k
    raise ValueError(f"no frame for {name}")


def frames_at(q):
    q = np.asarray(q, dtype=float)
    F = V.forward_joint_frames(q)
    F["world"] = np.eye(4)
    F["link2"] = V._trans_z(V.LINK2_ORIGIN_Z) @ V._rot_z(q[0])
    return F


def main():
    rec = _Recorder()
    V.meshcat = _Stand(rec)
    viewer = V.PumaViewer(scene_path=SCENE, open_browser=False)
    zero = np.zeros(6)
    viewer.set_q(zero)
    F0 = frames_at(zero)

    parts = []
    for name, e in rec.store.items():
        if name.startswith(HIDDEN) or "geom" not in e:
            continue
        key = frame_key(name)
        local = np.linalg.inv(F0[key]) @ e.get("tf", np.eye(4))
        mat = e.get("mat")
        parts.append({"name": name, "frame": key, "local": local.tolist(),
                      "geom": geom_json(e["geom"]),
                      "color": int(getattr(mat, "color", 0x888888)),
                      "opacity": float(getattr(mat, "opacity", 1.0)),
                      "transparent": bool(getattr(mat, "transparent", False))})

    C = {"z": {"link2": float(V.LINK2_ORIGIN_Z), "j3": float(V.JOINT3_ORIGIN_Z)},
         "o": {"j4": [float(x) for x in V.JOINT4_ORIGIN_IN_J3],
               "pivot": [float(x) for x in V.JOINT4_PIVOT],
               "j5": [float(x) for x in V.JOINT5_ORIGIN_IN_J4],
               "j6": [float(x) for x in V.JOINT6_ORIGIN_IN_J5],
               "j7": [float(x) for x in V.JOINT7_ORIGIN_IN_J6]},
         "axes": V.JOINT5_AXES.tolist()}

    tool_mm = (frames_at(CHECK_Q)["joint7"][:3, 3] * 1000.0).tolist()
    data = {"parts": parts, "consts": C, "limits": pc.joint_limits().tolist(),
            "home": HOME_DEG, "check": {"q": CHECK_Q, "tool_mm": tool_mm}}

    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(TEMPLATE.replace("/*DATA*/null", json.dumps(data)), encoding="utf-8")
    print(f"wrote {OUT.relative_to(ROOT)}: {len(parts)} arm parts. Open it by double-clicking.")


TEMPLATE = r'''<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>PUMA 560: key, keybox, obstacles</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>
html,body{margin:0;height:100%;font-family:system-ui,"Segoe UI",sans-serif;background:#f4f5f7}
#wrap{display:flex;height:100%}
#view{flex:1;min-width:0}
#panel{width:380px;padding:12px;box-sizing:border-box;overflow:auto;background:#fff;border-left:1px solid #ddd;font-size:13px}
h1{font-size:17px;margin:0 0 4px}
h2{font-size:14px;margin:14px 0 6px;border-bottom:1px solid #eee;padding-bottom:3px}
.sub{font-size:12px;color:#666;margin-bottom:8px}
.joint{margin:8px 0}
.joint label{display:flex;justify-content:space-between;font-weight:600;font-size:13px}
.joint input[type=range]{width:100%}
.hint{font-size:11px;color:#666}
.row{display:flex;gap:6px;margin:8px 0;align-items:center}
button{padding:5px 8px;font-size:13px;cursor:pointer}
.xyz{display:grid;grid-template-columns:repeat(3,1fr);gap:4px}
.xyz label{font-size:12px}
.xyz input,.obs input,.obs select{width:100%;box-sizing:border-box;font-size:12px}
.obs{border:1px solid #e3e3e3;border-radius:4px;padding:6px;margin:6px 0}
.obsHead{display:grid;grid-template-columns:28px 1fr 1fr 62px;gap:4px;align-items:center;margin-bottom:4px}
#readout{font-family:Consolas,monospace;font-size:12px;white-space:pre;background:#f0f2f5;padding:6px;border-radius:4px}
#status{font-size:12px;white-space:pre-wrap;margin-top:6px;min-height:3em}
#warn,#reachwarn{color:#b00020;font-size:12px;min-height:1.1em}
#check{font-size:12px;margin-top:6px}
</style>
</head>
<body>
<div id="wrap">
  <div id="view"></div>
  <div id="panel">
    <h1>PUMA 560 (viewer.py model)</h1>
    <div class="sub">Move one joint at a time. Edit the key, keybox and obstacles below, in mm.</div>
    <div id="sliders"></div>
    <div class="row"><button id="zero">All zero</button><button id="home">Home</button></div>
    <div id="readout"></div>
    <div id="status"></div>
    <div id="check"></div>
    <div id="warn"></div>
    <div id="reachwarn"></div>
    <div id="scene"></div>
  </div>
</div>

<script type="importmap">
{ "imports": {
    "three": "https://unpkg.com/three@0.160.0/build/three.module.js",
    "three/addons/": "https://unpkg.com/three@0.160.0/examples/jsm/" } }
</script>

<script type="module">
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

const DATA = /*DATA*/null;
const $ = id => document.getElementById(id);
const RAD = Math.PI / 180;
const MM = 1e-3;
const C = DATA.consts;
const SPACING = 0.003;     // surface sampling resolution, m
const REACH_MM = 700;      // workspace sphere, mm
const BOX_HALF_MM = 50;    // keybox: 100 mm cube
const RED = 0xdd2222;
let countVal = 4;          // number of obstacles for Randomise

// ---- joint frames: the same chain as forward_joint_frames in python/puma_sim/parts.py ----
const T = (x, y, z) => new THREE.Matrix4().makeTranslation(x, y, z);
const Rx = a => new THREE.Matrix4().makeRotationX(a);
const Ry = a => new THREE.Matrix4().makeRotationY(a);
const Rz = a => new THREE.Matrix4().makeRotationZ(a);
const mul = (...ms) => ms.reduce((a, b) => a.clone().multiply(b));
const fromRows = rows => new THREE.Matrix4().set(...rows.flat());
const AXES = fromRows(C.axes);
const pivot = (a, p) => mul(T(p[0], p[1], p[2]), Ry(a), T(-p[0], -p[1], -p[2]));

function frames(q) {
  const link2 = mul(T(0, 0, C.z.link2), Rz(q[0]));
  const joint3 = mul(link2, T(0, 0, C.z.j3), Ry(q[1]));
  const joint4 = mul(joint3, T(...C.o.j4), pivot(q[2], C.o.pivot));
  const joint5 = mul(joint4, T(...C.o.j5), AXES, Rx(q[3]));
  const joint6 = mul(joint5, T(...C.o.j6), AXES, Ry(q[4]));
  const joint7 = mul(joint6, T(...C.o.j7), Rx(q[5]));
  return { world: new THREE.Matrix4(), link2, joint3, joint4, joint5, joint6, joint7 };
}

// ---- scene ----
const view = $('view');
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(window.devicePixelRatio);
view.appendChild(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0xf4f5f7);
scene.add(new THREE.AmbientLight(0xffffff, 0.6));
const sun = new THREE.DirectionalLight(0xffffff, 0.8);
sun.position.set(1, -1, 2);
scene.add(sun);
const grid = new THREE.GridHelper(1.6, 32, 0xbbbbbb, 0xdddddd);
grid.rotation.x = Math.PI / 2;
scene.add(grid);
const sceneryGroup = new THREE.Group();
scene.add(sceneryGroup);

const camera = new THREE.PerspectiveCamera(45, 1, 0.01, 10);
camera.up.set(0, 0, 1);
camera.position.set(1.4, -1.4, 1.0);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(0.2, 0, 0.4);
const render = () => renderer.render(scene, camera);
controls.addEventListener('change', render);

function resize() {
  const w = view.clientWidth, h = view.clientHeight;
  renderer.setSize(w, h);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
  render();
}
window.addEventListener('resize', resize);

// ---- geometry from viewer.py ----
function makeGeometry(g) {
  if (g.kind === 'mesh') {
    const bg = new THREE.BufferGeometry();
    bg.setAttribute('position', new THREE.Float32BufferAttribute(g.vertices.flat(), 3));
    bg.setIndex(g.faces.flat());
    bg.computeVertexNormals();
    return bg;
  }
  if (g.kind === 'cylinder')
    return new THREE.CylinderGeometry(g.radiusTop, g.radiusBottom, g.height, g.radialSegments);
  if (g.kind === 'box') return new THREE.BoxGeometry(...g.lengths);
  if (g.kind === 'sphere') return new THREE.SphereGeometry(g.radius, 24, 16);
  throw new Error('unknown geometry ' + g.kind);
}

// ---- surface sampling: triangles split until edges are at most SPACING, then their corners ----
function sampleTri(a, b, c, out) {
  // Fixed barycentric grid per triangle: at most 6 steps per edge, so at most 28 points.
  const e = Math.max(
    Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]),
    Math.hypot(b[0] - c[0], b[1] - c[1], b[2] - c[2]),
    Math.hypot(c[0] - a[0], c[1] - a[1], c[2] - a[2]));
  const n = Math.min(6, Math.max(1, Math.ceil(e / (SPACING * 2))));
  for (let i = 0; i <= n; i++)
    for (let j = 0; j <= n - i; j++) {
      const u = i / n, v = j / n, w = 1 - u - v;
      out.push(w * a[0] + u * b[0] + v * c[0],
               w * a[1] + u * b[1] + v * c[1],
               w * a[2] + u * b[2] + v * c[2]);
    }
}

function geometrySamples(geo) {
  const pos = geo.attributes.position.array;
  const idx = geo.index ? geo.index.array : null;
  const n = idx ? idx.length : pos.length / 3;
  const P = i => [pos[3 * i], pos[3 * i + 1], pos[3 * i + 2]];
  const out = [];
  for (let t = 0; t < n; t += 3) {
    const i0 = idx ? idx[t] : t, i1 = idx ? idx[t + 1] : t + 1, i2 = idx ? idx[t + 2] : t + 2;
    sampleTri(P(i0), P(i1), P(i2), out, 0);
  }
  return Float32Array.from(out);
}

// Surface points of a cube of half-size h, centred on the origin (m).
function boxSurfaceLocal(h) {
  const out = [];
  const n = Math.max(2, Math.ceil((2 * h) / SPACING) + 1);
  for (let a = 0; a < n; a++)
    for (let b = 0; b < n; b++) {
      const u = -h + (2 * h * a) / (n - 1), v = -h + (2 * h * b) / (n - 1);
      out.push(h, u, v, -h, u, v, u, h, v, u, -h, v, u, v, h, u, v, -h);
    }
  return Float32Array.from(out);
}

// Key (5x): cube head 12.5 mm centred on the origin, pyramid 25 mm square base at x = -6.25 mm, tip at x = -43.75 mm.
function keyGeometry() {
  const cube = new THREE.BoxGeometry(12.5 * MM, 12.5 * MM, 12.5 * MM).toNonIndexed();
  const A = [-6.25, -12.5, -12.5], B = [-6.25, 12.5, -12.5], Cc = [-6.25, 12.5, 12.5], D = [-6.25, -12.5, 12.5];
  const Tp = [-43.75, 0, 0];
  const tris = [A, B, Cc, A, Cc, D, A, B, Tp, B, Cc, Tp, Cc, D, Tp, D, A, Tp];
  const pyr = new Float32Array(tris.length * 3);
  tris.forEach((p, i) => { pyr[3 * i] = p[0] * MM; pyr[3 * i + 1] = p[1] * MM; pyr[3 * i + 2] = p[2] * MM; });
  const cubePos = cube.attributes.position.array;
  const all = new Float32Array(cubePos.length + pyr.length);
  all.set(cubePos, 0);
  all.set(pyr, cubePos.length);
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(all, 3));
  geo.computeVertexNormals();
  return geo;
}
const keyGeo = keyGeometry();
const keyLocal = geometrySamples(keyGeo);
const BOX_SURF_LOCAL = boxSurfaceLocal(BOX_HALF_MM * MM);

// ---- arm parts (exported from viewer.py, obstacles from the page instead) ----
const arm = DATA.parts.filter(p => !p.name.startsWith('obstacles/')).map(p => {
  const geo = makeGeometry(p.geom);
  const mat = new THREE.MeshStandardMaterial({
    color: p.color, roughness: 0.55, metalness: 0.05, side: THREE.DoubleSide,
    transparent: p.transparent, opacity: p.opacity,
  });
  const mesh = new THREE.Mesh(geo, mat);
  mesh.matrixAutoUpdate = false;
  scene.add(mesh);
  return { name: p.name, mesh, key: p.frame, local: fromRows(p.local), base: p.color, samples: geometrySamples(geo) };
});

// Place every arm part and return the tool position in mm.
function pose(q) {
  const F = frames(q);
  for (const p of arm) p.mesh.matrix.multiplyMatrices(F[p.key], p.local);
  return new THREE.Vector3().setFromMatrixPosition(F.joint7).multiplyScalar(1000);
}

// World-space sample points of the whole arm at the current pose.
function armWorld() {
  let total = 0;
  for (const p of arm) total += p.samples.length;
  const out = new Float32Array(total);
  let k = 0;
  for (const p of arm) {
    const e = p.mesh.matrix.elements, s = p.samples;
    for (let i = 0; i < s.length; i += 3) {
      const x = s[i], y = s[i + 1], z = s[i + 2];
      out[k++] = e[0] * x + e[4] * y + e[8] * z + e[12];
      out[k++] = e[1] * x + e[5] * y + e[9] * z + e[13];
      out[k++] = e[2] * x + e[6] * y + e[10] * z + e[14];
    }
  }
  return out;
}

// ---- inside tests (metres). Obstacles are {type:'box', c, h} or {type:'sphere', c, r} ----
function inside(o, x, y, z) {
  if (o.type === 'sphere') {
    const dx = x - o.c[0], dy = y - o.c[1], dz = z - o.c[2];
    return dx * dx + dy * dy + dz * dz <= o.r * o.r;
  }
  return Math.abs(x - o.c[0]) <= o.h && Math.abs(y - o.c[1]) <= o.h && Math.abs(z - o.c[2]) <= o.h;
}
function anyInside(arr, o) {
  for (let i = 0; i < arr.length; i += 3) if (inside(o, arr[i], arr[i + 1], arr[i + 2])) return true;
  return false;
}
const offset = (arr, c) => {
  const out = new Float32Array(arr.length);
  for (let i = 0; i < arr.length; i++) out[i] = arr[i] + c[i % 3];
  return out;
};

// ---- scene state, in mm ----
let ST = { key: { x: 0, y: 0, z: 0 }, box: { x: 0, y: 0, z: 0 }, obstacles: [] };
let keyWorld = new Float32Array(0), keyBoxM = null, obsM = [], armHome = new Float32Array(0);

// Objects in metres, from the state.
function build(cand) {
  const kc = [cand.key.x * MM, cand.key.y * MM, cand.key.z * MM];
  const bc = [cand.box.x * MM, cand.box.y * MM, cand.box.z * MM];
  const obs = cand.obstacles.map(o => {
    const c = [o.x * MM, o.y * MM, o.z * MM];
    return o.type === 'box' ? { type: 'box', c, h: o.size * MM / 2 } : { type: 'sphere', c, r: o.size * MM };
  });
  return {
    kc, bc, obs,
    box: { type: 'box', c: bc, h: BOX_HALF_MM * MM },
    keyWorld: offset(keyLocal, kc),
    boxSurf: offset(BOX_SURF_LOCAL, bc),
  };
}

// Key and keybox touch sample sets with the arm, the key and the obstacles. Returns true if a layout is valid.
function keyTouchesArm(kw, home) {
  const near = 0.003;
  let x0 = Infinity, y0 = Infinity, z0 = Infinity, x1 = -Infinity, y1 = -Infinity, z1 = -Infinity;
  for (let i = 0; i < kw.length; i += 3) {
    x0 = Math.min(x0, kw[i]); x1 = Math.max(x1, kw[i]);
    y0 = Math.min(y0, kw[i + 1]); y1 = Math.max(y1, kw[i + 1]);
    z0 = Math.min(z0, kw[i + 2]); z1 = Math.max(z1, kw[i + 2]);
  }
  for (let i = 0; i < home.length; i += 3) {
    const x = home[i], y = home[i + 1], z = home[i + 2];
    if (x < x0 - near || x > x1 + near || y < y0 - near || y > y1 + near || z < z0 - near || z > z1 + near) continue;
    for (let j = 0; j < kw.length; j += 3) {
      const dx = x - kw[j], dy = y - kw[j + 1], dz = z - kw[j + 2];
      if (dx * dx + dy * dy + dz * dz <= near * near) return true;
    }
  }
  return false;
}

function layoutOK(cand) {
  const B = build(cand);
  for (const o of B.obs) {
    if (anyInside(armHome, o)) return false;        // obstacle vs arm
    if (anyInside(B.keyWorld, o)) return false;     // obstacle vs key
    if (anyInside(B.boxSurf, o)) return false;      // obstacle vs keybox
    if (inside(B.box, o.c[0], o.c[1], o.c[2])) return false;  // obstacle centre inside keybox
  }
  if (anyInside(armHome, B.box)) return false;      // keybox vs arm
  if (anyInside(B.keyWorld, B.box)) return false;   // key starts inside keybox
  if (keyTouchesArm(B.keyWorld, armHome)) return false;  // key vs arm
  return true;
}

// ---- collisions: an arm part turns red when any of its samples is inside an obstacle ----
function armCollisions() {
  const hit = [];
  for (const p of arm) {
    const e = p.mesh.matrix.elements, s = p.samples;
    let touching = false;
    for (let i = 0; i < s.length && !touching; i += 3) {
      const x = s[i], y = s[i + 1], z = s[i + 2];
      const wx = e[0] * x + e[4] * y + e[8] * z + e[12];
      const wy = e[1] * x + e[5] * y + e[9] * z + e[13];
      const wz = e[2] * x + e[6] * y + e[10] * z + e[14];
      for (const o of obsM) if (inside(o, wx, wy, wz)) { touching = true; break; }
    }
    p.mesh.material.color.setHex(touching ? RED : p.base);
    if (touching) hit.push(p.name);
  }
  return hit;
}

function keyInBox() {
  if (!keyBoxM) return false;
  return anyInside(keyWorld, keyBoxM);
}

// ---- drawing the key, keybox, obstacles and workspace warnings ----
function refreshScene() {
  const B = build(ST);
  keyWorld = B.keyWorld;
  keyBoxM = B.box;
  obsM = B.obs;
  sceneryGroup.clear();

  const km = new THREE.Mesh(keyGeo, new THREE.MeshStandardMaterial({ color: 0xd4af37, metalness: 0.5, roughness: 0.35 }));
  km.position.set(...B.kc);
  sceneryGroup.add(km);

  const bm = new THREE.Mesh(new THREE.BoxGeometry(2 * BOX_HALF_MM * MM, 2 * BOX_HALF_MM * MM, 2 * BOX_HALF_MM * MM),
    new THREE.MeshStandardMaterial({ color: 0x33aa55, transparent: true, opacity: 0.35 }));
  bm.position.set(...B.bc);
  sceneryGroup.add(bm);

  for (const o of ST.obstacles) {
    const geo = o.type === 'box'
      ? new THREE.BoxGeometry(o.size * MM, o.size * MM, o.size * MM)
      : new THREE.SphereGeometry(o.size * MM, 24, 16);
    const m = new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ color: 0x7788aa, transparent: true, opacity: 0.85 }));
    m.position.set(o.x * MM, o.y * MM, o.z * MM);
    sceneryGroup.add(m);
  }

  const outside = [ST.key, ST.box, ...ST.obstacles]
    .filter(p => Math.hypot(p.x, p.y, p.z) > REACH_MM || p.z < 0);
  $('reachwarn').textContent = outside.length ? 'some objects are outside the 400 mm workspace' : '';
  render();
}

// ---- status and readout ----
function update() {
  JOINTS.forEach((j, i) => { $(`v${i}`).textContent = j.value.toFixed(1) + ' deg'; });
  const t = pose(JOINTS.map(j => j.value * RAD));
  $('readout').textContent = 'tool position, base frame (mm)\n' +
    `  x ${t.x.toFixed(1).padStart(8)}\n  y ${t.y.toFixed(1).padStart(8)}\n  z ${t.z.toFixed(1).padStart(8)}`;
  $('warn').textContent = Math.abs(JOINTS[4].value) < 5
    ? 'Wrist near singular (q5 near 0): joints 4 and 6 align.' : '';
  const hit = armCollisions();
  const lines = [
    keyInBox() ? 'KEY IN THE KEYBOX: success' : 'key not in the keybox',
    hit.length ? 'arm touching obstacles: ' + hit.join(', ') : 'arm clear of obstacles',
  ];
  $('status').textContent = lines.join('\n');
  render();
}

// ---- randomising and the scene editor ----
const rnd = (a, b) => a + (b - a) * Math.random();
function randPoint(zmin) {
  for (;;) {
    const x = rnd(-REACH_MM, REACH_MM), y = rnd(-REACH_MM, REACH_MM), z = rnd(zmin, REACH_MM);
    if (Math.hypot(x, y, z) <= REACH_MM) return { x: Math.round(x), y: Math.round(y), z: Math.round(z) };
  }
}
function newObstacle() {
  const type = Math.random() < 0.5 ? 'box' : 'sphere';
  const size = Math.round(rnd(50, 100));
  const half = type === 'box' ? size / 2 : size;
  return { type, size, ...randPoint(half) };
}
function clampSize(o) {
  if (!o.type) return;
  const [lo, hi] = [50, 100];
  o.size = Math.min(hi, Math.max(lo, o.size));
}

function randomise() {
  for (let attempt = 0; attempt < 800; attempt++) {
    const cand = {
      key: randPoint(25),
      box: randPoint(BOX_HALF_MM),
      obstacles: Array.from({ length: countVal }, newObstacle),
    };
    if (layoutOK(cand)) {
      ST = cand;
      rebuildUI();
      refreshScene();
      update();
      return;
    }
  }
  $('status').textContent = 'could not place everything with ' + countVal +
    ' obstacles. Lower the count and press Randomise again.';
}

const xyz = (tag, idx, o) => ['x', 'y', 'z'].map(a =>
  `<label>${a}<input type="number" step="1" data-obj="${tag}" data-index="${idx}" data-field="${a}" value="${o[a]}"></label>`
).join('');

function obstacleRows() {
  return ST.obstacles.map((o, i) => `
    <div class="obs">
      <div class="obsHead">
        <span>#${i + 1}</span>
        <select data-obj="obs" data-index="${i}" data-field="type">
          <option value="box"${o.type === 'box' ? ' selected' : ''}>box</option>
          <option value="sphere"${o.type === 'sphere' ? ' selected' : ''}>sphere</option>
        </select>
        <label>${o.type === 'box' ? 'side 50-100' : 'radius 50-100'}
          <input type="number" step="1" data-obj="obs" data-index="${i}" data-field="size" value="${o.size}"></label>
        <button data-action="remove" data-index="${i}">remove</button>
      </div>
      <div class="xyz">${xyz('obs', i, o)}</div>
    </div>`).join('');
}

function rebuildUI() {
  $('scene').innerHTML = `
    <h2>Key (gold, mm, centre of its cube head)</h2>
    <div class="xyz">${xyz('key', 0, ST.key)}</div>
    <h2>Keybox (green, 20 mm cube, mm, centre)</h2>
    <div class="xyz">${xyz('box', 0, ST.box)}</div>
    <h2>Obstacles</h2>
    ${obstacleRows()}
    <div class="row"><button data-action="add">Add obstacle</button></div>
    <div class="row">
      <label>count <input id="count" type="number" min="0" max="10" value="${countVal}" style="width:56px"></label>
      <button data-action="randomise">Randomise</button>
    </div>`;
}

$('scene').addEventListener('change', e => {
  const el = e.target;
  if (el.id === 'count') {
    countVal = Math.max(0, Math.min(10, parseInt(el.value, 10) || 0));
    return;
  }
  const tag = el.dataset.obj;
  if (!tag) return;
  const field = el.dataset.field;
  const o = tag === 'key' ? ST.key : tag === 'box' ? ST.box : ST.obstacles[+el.dataset.index];
  if (field === 'type') {
    o.type = el.value;
    clampSize(o);
    rebuildUI();
  } else if (field === 'size') {
    const v = parseFloat(el.value);
    if (Number.isNaN(v)) return;
    o.size = v;
    clampSize(o);
    rebuildUI();
  } else {
    const v = parseFloat(el.value);
    if (Number.isNaN(v)) return;
    o[field] = v;
  }
  refreshScene();
  update();
});

$('scene').addEventListener('click', e => {
  const b = e.target.closest('button');
  if (!b) return;
  const action = b.dataset.action;
  if (action === 'randomise') {
    const el = document.getElementById('count');
    if (el) countVal = Math.max(0, Math.min(10, parseInt(el.value, 10) || 0));
    randomise();
    return;
  }
  if (action === 'add') ST.obstacles.push(newObstacle());
  else if (action === 'remove') ST.obstacles.splice(+b.dataset.index, 1);
  else return;
  rebuildUI();
  refreshScene();
  update();
});

// ---- joint sliders ----
const JOINTS = DATA.limits.map((lim, i) => ({
  label: 'q' + (i + 1), lo: lim[0] / RAD, hi: lim[1] / RAD, value: DATA.home[i],
}));
JOINTS.forEach((j, i) => {
  const div = document.createElement('div');
  div.className = 'joint';
  div.innerHTML =
    `<label><span>${j.label}</span><span id="v${i}"></span></label>` +
    `<input type="range" id="s${i}" min="${Math.ceil(j.lo)}" max="${Math.floor(j.hi)}" step="0.5">` +
    `<div class="hint">${j.lo.toFixed(0)} to ${j.hi.toFixed(0)} deg</div>`;
  $('sliders').appendChild(div);
  $(`s${i}`).addEventListener('input', e => {
    j.value = parseFloat(e.target.value);
    update();
  });
});
function setAll(vals) {
  JOINTS.forEach((j, i) => { j.value = vals[i]; $(`s${i}`).value = vals[i]; });
  update();
}
$('zero').onclick = () => setAll(JOINTS.map(() => 0));
$('home').onclick = () => setAll(DATA.home);

// ---- start: model check, home pose, then a random scene ----
resize();
{
  const t = pose(DATA.check.q.map(v => v));
  const p = DATA.check.tool_mm;
  const d = Math.hypot(t.x - p[0], t.y - p[1], t.z - p[2]);
  $('check').textContent = d < 1e-6
    ? `Model check: matches viewer.py (difference ${d.toExponential(1)} mm)`
    : `Model check FAILED: differs from viewer.py by ${d.toFixed(3)} mm`;
  $('check').style.color = d < 1e-6 ? '#2e7d32' : '#b00020';
}
pose(DATA.home.map(d => d * RAD));
armHome = armWorld();
randomise();

// ================= Motion planning in the browser =================
let planning = false;
const PLAN = { step: 0.2, edge: 0.05, maxIter: 4000, timeMs: 90000 };
const TOUCH_T = T(-0.04375, 0, 0);     // touch point: centre of the hand cube
const LIM = JOINTS.map(j => [j.lo * RAD, j.hi * RAD]);
const tick = () => new Promise(r => setTimeout(r, 0));
const setPlanStatus = t => { $('status').textContent = t; };
const planFail = t => setPlanStatus('FAILED: ' + t);
const randomQ = () => LIM.map(([a, b]) => a + (b - a) * Math.random());
const clampQ = q => q.map((v, j) => Math.min(LIM[j][1], Math.max(LIM[j][0], v)));
const dist2 = (a, b) => { let s = 0; for (let j = 0; j < 6; j++) { const d = a[j] - b[j]; s += d * d; } return s; };
const maxDiff = (a, b) => { let m = 0; for (let j = 0; j < 6; j++) m = Math.max(m, Math.abs(a[j] - b[j])); return m; };

// Arm sample points, thinned to about 4000 in total so one collision check stays fast.
const armSamples = (() => {
  let total = 0;
  for (const p of arm) total += p.samples.length / 3;
  const stride = Math.max(1, Math.ceil(total / 4000));
  return arm.map(p => {
    const keep = [];
    const n = p.samples.length / 3;
    for (let i = 0; i < n; i += stride) keep.push(p.samples[3 * i], p.samples[3 * i + 1], p.samples[3 * i + 2]);
    return { key: p.key, local: p.local, pts: keep };
  });
})();

function armPointsWorld(q) {
  const F = frames(q), out = [];
  for (const p of armSamples) {
    const e = F[p.key].clone().multiply(p.local).elements, s = p.pts;
    for (let i = 0; i < s.length; i += 3) {
      const x = s[i], y = s[i + 1], z = s[i + 2];
      out.push(e[0] * x + e[4] * y + e[8] * z + e[12],
               e[1] * x + e[5] * y + e[9] * z + e[13],
               e[2] * x + e[6] * y + e[10] * z + e[14]);
    }
  }
  return out;
}

function keyAt(M) {
  const e = M.elements, s = keyLocal, out = new Array(s.length);
  for (let i = 0; i < s.length; i += 3) {
    const x = s[i], y = s[i + 1], z = s[i + 2];
    out[i] = e[0] * x + e[4] * y + e[8] * z + e[12];
    out[i + 1] = e[1] * x + e[5] * y + e[9] * z + e[13];
    out[i + 2] = e[2] * x + e[6] * y + e[10] * z + e[14];
  }
  return out;
}
const attachedKeyPts = q => keyAt(frames(q).joint7.clone().multiply(TOUCH_T));
const hitsAny = (pts, objs) => {
  for (let i = 0; i < pts.length; i += 3)
    for (const o of objs) if (inside(o, pts[i], pts[i + 1], pts[i + 2])) return true;
  return false;
};
// The free key is approximated by one box covering its whole length (x from -43.75 to 6.25 mm).
const freeKeyObj = B => ({ type: 'box', c: [B.kc[0] - 0.01875, B.kc[1], B.kc[2]], h: 0.025 });

// mode: 'free' (home to above key), 'approach' (key not an obstacle), 'carry' (key attached), 'place'
function collides(q, mode, B) {
  const ap = armPointsWorld(q);
  if (mode === 'free') return hitsAny(ap, [...B.obs, B.box, freeKeyObj(B)]);
  if (mode === 'approach') return hitsAny(ap, [...B.obs, B.box]);
  if (mode === 'carry') return hitsAny(ap, [...B.obs, B.box]) || hitsAny(attachedKeyPts(q), B.obs);
  return hitsAny(ap, B.obs) || hitsAny(attachedKeyPts(q), B.obs);   // 'place'
}

// ---- inverse kinematics for the touch point (position only), damped least squares ----
function touchPos(q) {
  const M = frames(q).joint7.clone().multiply(TOUCH_T);
  return [M.elements[12], M.elements[13], M.elements[14]];
}
function solve3(A, b) {
  const det = m => m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                 - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                 + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  const D = det(A);
  if (Math.abs(D) < 1e-18) return null;
  const out = [0, 0, 0];
  for (let c = 0; c < 3; c++) out[c] = det(A.map((row, i) => row.map((v, j) => (j === c ? b[i] : v)))) / D;
  return out;
}
function ikTouch(target, seed) {
  const starts = [clampQ(seed.slice()), randomQ(), randomQ(), randomQ(), randomQ()];
  for (const s of starts) {
    let q = clampQ(s.slice());
    for (let it = 0; it < 150; it++) {
      const p = touchPos(q);
      const e = [target[0] - p[0], target[1] - p[1], target[2] - p[2]];
      if (Math.hypot(e[0], e[1], e[2]) < 1e-6) return q;
      const h = 1e-6, J = [[0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0]];
      for (let j = 0; j < 6; j++) {
        const qp = q.slice(); qp[j] += h;
        const pp = touchPos(qp);
        for (let k = 0; k < 3; k++) J[k][j] = (pp[k] - p[k]) / h;
      }
      const A = [0, 1, 2].map(i => [0, 1, 2].map(j => {
        let v = i === j ? 1e-6 : 0;
        for (let k = 0; k < 6; k++) v += J[i][k] * J[j][k];
        return v;
      }));
      const y = solve3(A, e);
      if (!y) break;
      const dq = [0, 1, 2, 3, 4, 5].map(j => J[0][j] * y[0] + J[1][j] * y[1] + J[2][j] * y[2]);
      const n = Math.max(...dq.map(Math.abs));
      const sc = n > 0.1 ? 0.1 / n : 1;
      q = clampQ(q.map((v, j) => v + sc * dq[j]));
    }
  }
  return null;
}

// Straight-line touch-point motion from q0 to target, with IK at each of 25 steps.
function lineIK(q0, target, ok) {
  const p0 = touchPos(q0), steps = 25, out = [];
  let q = q0.slice();
  for (let k = 1; k <= steps; k++) {
    const t = k / steps;
    const qn = ikTouch([0, 1, 2].map(i => p0[i] + (target[i] - p0[i]) * t), q);
    if (!qn || maxDiff(qn, q) > 0.3 || !ok(qn)) return null;
    out.push(qn);
    q = qn;
  }
  return out;
}

// ---- RRT-Connect in joint space ----
function nearestIdx(Tr, q) {
  let best = 0, bd = Infinity;
  for (let i = 0; i < Tr.length; i++) { const d = dist2(Tr[i].q, q); if (d < bd) { bd = d; best = i; } }
  return best;
}
function steer(a, b, step) {
  const d = maxDiff(a, b);
  if (d <= step) return b.slice();
  const t = step / d;
  return a.map((v, j) => v + (b[j] - v) * t);
}
function edgeFree(a, b, ok) {
  const n = Math.max(1, Math.ceil(maxDiff(a, b) / PLAN.edge));
  for (let k = 1; k <= n; k++) {
    const t = k / n;
    if (!ok(a.map((v, j) => v + (b[j] - v) * t))) return false;
  }
  return true;
}
function branch(Tr, i) {
  const out = [];
  for (let k = i; k >= 0; k = Tr[k].p) out.push(Tr[k].q);
  return out.reverse();
}
async function rrt(qs, qg, ok, label) {
  const t0 = performance.now();
  const T0 = [{ q: qs, p: -1 }], T1 = [{ q: qg, p: -1 }];
  let a = 0;
  for (let it = 0; it < PLAN.maxIter; it++) {
    if (performance.now() - t0 > PLAN.timeMs) break;
    if (it % 10 === 0) { setPlanStatus(`${label}: searching (${it} of ${PLAN.maxIter})`); await tick(); }
    const TA = a === 0 ? T0 : T1, TB = a === 0 ? T1 : T0;
    const qr = randomQ();
    const ia = nearestIdx(TA, qr);
    const qn = steer(TA[ia].q, qr, PLAN.step);
    if (ok(qn) && edgeFree(TA[ia].q, qn, ok)) {
      TA.push({ q: qn, p: ia });
      const na = TA.length - 1;
      let ib = nearestIdx(TB, qn), reached = false;
      for (let k = 0; k < 200; k++) {
        const qb = steer(TB[ib].q, qn, PLAN.step);
        if (!ok(qb) || !edgeFree(TB[ib].q, qb, ok)) break;
        TB.push({ q: qb, p: ib });
        ib = TB.length - 1;
        if (maxDiff(qb, qn) < 1e-9) { reached = true; break; }
      }
      if (reached) {
        const i0 = a === 0 ? na : ib, i1 = a === 0 ? ib : na;
        return branch(T0, i0).concat(branch(T1, i1).reverse().slice(1));
      }
    }
    a = 1 - a;
  }
  return null;
}

// ---- playback: arm and key move together; the key is attached from stage 2 on ----
async function playSteps(steps, kc) {
  const keyMesh = sceneryGroup.children[0];
  keyMesh.matrixAutoUpdate = false;
  const free = new THREE.Matrix4().makeTranslation(kc[0], kc[1], kc[2]);
  for (const s of steps) {
    pose(s.q);
    keyMesh.matrix.copy(s.attached ? frames(s.q).joint7.clone().multiply(TOUCH_T) : free);
    s.q.forEach((v, i) => {
      JOINTS[i].value = v / RAD;
      $(`s${i}`).value = v / RAD;
      $(`v${i}`).textContent = (v / RAD).toFixed(1) + ' deg';
    });
    render();
    await new Promise(r => setTimeout(r, 30));
  }
}

async function runTask() {
  if (planning) return;
  planning = true;
  $('runTask').disabled = true;
  try {
    const B = build(ST);
    const kc = B.kc, bc = B.bc, home = DATA.home.map(d => d * RAD);
    const freeOK = q => !collides(q, 'free', B);

    setPlanStatus('Stage 1/3: home to the key');
    const qPre = ikTouch([kc[0], kc[1], kc[2] + 0.08], home);
    if (!qPre || !freeOK(qPre)) return planFail('no collision-free pose above the key');
    const s1 = await rrt(home, qPre, freeOK, 'Stage 1/3');
    if (!s1) return planFail('stage 1: no path from home to above the key');

    setPlanStatus('Stage 1/3: lowering onto the key');
    const s2 = lineIK(qPre, kc, q => !collides(q, 'approach', B));
    if (!s2) return planFail('stage 1: the final approach to the key is blocked');
    const qG = s2[s2.length - 1];

    setPlanStatus('Stage 2/3: carrying the key around the obstacles');
    const qP = ikTouch([bc[0], bc[1], bc[2] + 0.08], qG);
    if (!qP || collides(qP, 'carry', B)) return planFail('no collision-free pose above the keybox');
    const s3 = await rrt(qG, qP, q => !collides(q, 'carry', B), 'Stage 2/3');
    if (!s3) return planFail('stage 2: no path around the obstacles');

    setPlanStatus('Stage 3/3: lowering the key into the keybox');
    const s4 = lineIK(qP, bc, q => !collides(q, 'place', B));
    if (!s4) return planFail('stage 3: the final lowering into the keybox is blocked');
    const qEnd = s4[s4.length - 1];
    const success = hitsAny(keyAt(frames(qEnd).joint7.clone().multiply(TOUCH_T)), [B.box]);

    const steps = [
      ...s1.map(q => ({ q, attached: false })),
      ...s2.map(q => ({ q, attached: false })),
      ...s3.map(q => ({ q, attached: true })),
      ...s4.map(q => ({ q, attached: true })),
    ];
    await playSteps(steps, kc);
    setPlanStatus(success ? 'SUCCESS: the key is inside the keybox'
                          : 'Finished, but the key did not reach the keybox');
  } catch (e) {
    planFail('error: ' + e.message);
  } finally {
    planning = false;
    $('runTask').disabled = false;
  }
}

{
  const bar = document.createElement('div');
  bar.className = 'row';
  bar.innerHTML = '<button id="runTask">Run task</button>';
  $('readout').after(bar);
  $('runTask').onclick = runTask;
}
setAll(DATA.home);
</script>
</body>
</html>
'''


if __name__ == "__main__":
    main()
