#!/usr/bin/env python
"""Build docs/index1.html from docs/index.html, adding the new features.

docs/index.html is only read, never written. Every edit must match exactly once;
if one does not, the script stops and writes nothing.

Run from the project root:
    python tools/make_index1.py
"""
import hashlib
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
SRC = ROOT / "docs" / "index.html"
DST = ROOT / "docs" / "index1.html"

IMPORT = ("import { ConvexGeometry } from "
          "'https://unpkg.com/three@0.160.0/examples/jsm/geometries/ConvexGeometry.js';")

ARM_RETURN_NEW = r'''  const s = geometrySamples(geo);
  const pts = [];
  for (let i = 0; i < s.length; i += 3) pts.push(new THREE.Vector3(s[i], s[i + 1], s[i + 2]));
  const hull = new THREE.Mesh(new ConvexGeometry(pts), new THREE.MeshBasicMaterial({
    color: p.color, transparent: true, opacity: 0.25, depthWrite: false,
  }));
  hull.matrixAutoUpdate = false;
  hull.visible = false;
  scene.add(hull);
  return { name: p.name, mesh, hull, key: p.frame, local: fromRows(p.local), base: p.color, samples: s };'''

POSE_NEW = r'''  for (const p of arm) {
    p.mesh.matrix.multiplyMatrices(F[p.key], p.local);
    p.hull.matrix.copy(p.mesh.matrix);
  }'''

BAR_NEW = r'''  bar.innerHTML = '<button id="runTask">Run task</button> <span id="timer" style="font-variant-numeric:tabular-nums;font-weight:600">00:00.00</span>';'''

PLAYBACK = r'''const PLAY = { fast: 30, slow: 60, minBrake: 0.5, brakeDist: 0.06 };  // ms per sample; brake distance in m

const gapBox = (x, y, z, c, h) => Math.hypot(
  Math.max(Math.abs(x - c[0]) - h, 0),
  Math.max(Math.abs(y - c[1]) - h, 0),
  Math.max(Math.abs(z - c[2]) - h, 0));
const gapObj = (x, y, z, o) => o.type === 'sphere'
  ? Math.max(0, Math.hypot(x - o.c[0], y - o.c[1], z - o.c[2]) - o.r)
  : gapBox(x, y, z, o.c, o.h);

// 1 = full speed, PLAY.minBrake = slowest. Slows near the keybox, near the key while it is free,
// and near obstacles.
function brakeFactor(q, B, attached) {
  const e = frames(q).joint7.clone().multiply(TOUCH_T).elements;
  const tx = e[12], ty = e[13], tz = e[14];
  let g = gapBox(tx, ty, tz, B.box.c, B.box.h);
  if (!attached) g = Math.min(g, Math.max(0, Math.hypot(tx - B.kc[0], ty - B.kc[1], tz - B.kc[2]) - 0.03));
  const P = armPointsWorld(q);
  for (const o of B.obs) {
    for (let i = 0; i < P.length; i += 9) g = Math.min(g, gapObj(P[i], P[i + 1], P[i + 2], o));
  }
  return Math.max(PLAY.minBrake, Math.min(1, g / PLAY.brakeDist));
}

let tStart = 0, tHandle = null;
const timerFmt = ms => {
  const cs = Math.floor(ms / 10) % 100, s = Math.floor(ms / 1000) % 60, m = Math.floor(ms / 60000);
  return `${String(m).padStart(2, '0')}:${String(s).padStart(2, '0')}.${String(cs).padStart(2, '0')}`;
};
function timerStart() {
  tStart = performance.now();
  clearInterval(tHandle);
  tHandle = setInterval(() => { $('timer').textContent = timerFmt(performance.now() - tStart); }, 50);
}
function timerStop() {
  clearInterval(tHandle);
  $('timer').textContent = timerFmt(performance.now() - tStart);
}

async function playSteps(steps, kc, B) {
  const keyMesh = sceneryGroup.children[0];
  keyMesh.matrixAutoUpdate = false;
  const free = new THREE.Matrix4().makeTranslation(kc[0], kc[1], kc[2]);
  timerStart();
  for (const s of steps) {
    pose(s.q);
    keyMesh.matrix.copy(s.attached ? frames(s.q).joint7.clone().multiply(TOUCH_T) : free);
    s.q.forEach((v, i) => {
      JOINTS[i].value = v / RAD;
      $(`s${i}`).value = v / RAD;
      $(`v${i}`).textContent = (v / RAD).toFixed(1) + ' deg';
    });
    render();
    const base = s.slow ? PLAY.slow : PLAY.fast;
    await new Promise(r => setTimeout(r, base / brakeFactor(s.q, B, s.attached)));
  }
  timerStop();
}

let pathLines = [];
function drawPath(qs, color) {
  const pts = qs.map(q => new THREE.Vector3().setFromMatrixPosition(frames(q).joint7));
  const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts),
                              new THREE.LineBasicMaterial({ color }));
  scene.add(line);
  pathLines.push(line);
}

'''

HULL_TOGGLE = r'''{
  const b = document.createElement('button');
  b.textContent = 'Show link hulls';
  b.onclick = () => {
    const on = !arm[0].hull.visible;
    arm.forEach(p => { p.hull.visible = on; });
    b.textContent = on ? 'Hide link hulls' : 'Show link hulls';
    render();
  };
  $('runTask').after(b);
}
'''


def replace_once(text, old, new, label):
    found = text.count(old)
    if found != 1:
        sys.exit(f"STOP at '{label}': expected 1 match in index.html, found {found}. "
                 "index1.html was not written.")
    return text.replace(old, new)


def main():
    before = hashlib.sha256(SRC.read_bytes()).hexdigest()
    text = SRC.read_text(encoding="utf-8")

    text = replace_once(text, "const $ = id => document.getElementById(id);",
                        IMPORT + "\nconst $ = id => document.getElementById(id);", "import")

    text = replace_once(text,
        "  return { name: p.name, mesh, key: p.frame, local: fromRows(p.local), base: p.color, samples: geometrySamples(geo) };",
        ARM_RETURN_NEW, "arm return")

    text = replace_once(text,
        "  for (const p of arm) p.mesh.matrix.multiplyMatrices(F[p.key], p.local);",
        POSE_NEW, "pose")

    start = text.find("async function playSteps(steps, kc) {")
    end = text.find("async function runTask() {")
    if start < 0 or end < 0 or end < start:
        sys.exit("STOP at 'playSteps block': anchors not found. index1.html was not written.")
    text = text[:start] + PLAYBACK + text[end:]

    text = replace_once(text,
        "  bar.innerHTML = '<button id=\"runTask\">Run task</button>';",
        BAR_NEW, "run button")

    text = replace_once(text, "  planning = true;",
        "  planning = true;\n  pathLines.forEach(l => { scene.remove(l); l.geometry.dispose(); });\n  pathLines = [];",
        "planning flag")

    text = replace_once(text, "    const qG = s2[s2.length - 1];",
        "    const qG = s2[s2.length - 1];\n    drawPath([...s1, ...s2], 0x2e7d32);", "qG")

    text = replace_once(text, "    const qEnd = s4[s4.length - 1];",
        "    const qEnd = s4[s4.length - 1];\n    drawPath([...s3, ...s4], 0x1565c0);", "qEnd")

    text = replace_once(text, "...s1.map(q => ({ q, attached: false })),",
        "...s1.map(q => ({ q, attached: false, slow: true })),", "s1 steps")
    text = replace_once(text, "...s2.map(q => ({ q, attached: false })),",
        "...s2.map(q => ({ q, attached: false, slow: true })),", "s2 steps")
    text = replace_once(text, "...s3.map(q => ({ q, attached: true })),",
        "...s3.map(q => ({ q, attached: true, slow: true })),", "s3 steps")
    text = replace_once(text, "...s4.map(q => ({ q, attached: true })),",
        "...s4.map(q => ({ q, attached: true, slow: true })),", "s4 steps")

    text = replace_once(text, "await playSteps(steps, kc);",
        "await playSteps(steps, kc, B);", "playSteps call")

    text = replace_once(text, "\nsetAll(DATA.home);",
        "\n" + HULL_TOGGLE + "setAll(DATA.home);", "setAll at end")

    if hashlib.sha256(SRC.read_bytes()).hexdigest() != before:
        sys.exit("index.html changed during the run; aborting.")
    DST.write_text(text, encoding="utf-8")
    print(f"Wrote {DST.relative_to(ROOT)}. docs/index.html was not changed.")


if __name__ == "__main__":
    main()