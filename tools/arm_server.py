#!/usr/bin/env python
"""Local server for web/puma_control.html.

Serves the page and three endpoints on the same origin:
  GET  /api/frames?q=q1,...,q6   joint frames from python/puma_sim/parts.py (the viewer's model)
  GET  /api/scene                obstacles from scenes/measured_scene.yaml
  GET  /api/limits               joint limits (rad) from the C++ core
  POST /api/plan                 {"start": [...], "goal": [...]} -> path from the C++ core

Run from the project root:
    PYTHONPATH="python;bindings_build" python tools/arm_server.py
Then open http://localhost:8000/puma_control.html
"""
import http.server
import json
import pathlib
import sys
from urllib.parse import parse_qs, urlparse

import numpy as np
import puma_core as pc

import puma_sim.parts as P
from puma_sim.scene import PLAN_MARGIN, inflate_scene, load_scene

ROOT = pathlib.Path(__file__).resolve().parents[1]
WEB = ROOT / "web"
SCENE = ROOT / "scenes" / "measured_scene.yaml"
PORT = 8000


def frames(q):
    out = {"link2": P.measured_frame("link2", q).tolist()}
    for name, M in P.forward_joint_frames(q).items():
        out[name] = M.tolist()
    return out


def scene_json():
    spheres, boxes = load_scene(SCENE)
    return {"spheres": spheres.tolist(), "boxes": boxes.tolist()}


def plan(start, goal):
    spheres, boxes = inflate_scene(*load_scene(SCENE), PLAN_MARGIN)
    if pc.in_collision(start, spheres, boxes):
        return {"ok": False, "reason": "start in collision"}
    if pc.in_collision(goal, spheres, boxes):
        return {"ok": False, "reason": "goal in collision"}
    result, seed = None, None
    for s in range(1, 11):
        p = pc.plan_rrt_connect(start, goal, spheres, boxes, seed=s, max_iterations=20000)
        if p["ok"]:
            result, seed = p, s
            break
    if result is None:
        return {"ok": False, "reason": "planner failed on all seeds"}
    verts = pc.shortcut_path(result["path"], spheres, boxes)
    rt = pc.retime_waypoints(verts, 100, spheres, boxes)
    if not rt["ok"]:
        return {"ok": False, "reason": rt["reason"]}
    q = np.asarray(rt["q"])
    clear = min(pc.clearance(x, spheres, boxes) for x in q)
    return {"ok": True, "seed": seed, "iterations": int(result["iterations"]),
            "q": q.tolist(), "min_clearance": float(clear)}


class Handler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(WEB), **kwargs)

    def _send(self, obj, code=200):
        body = json.dumps(obj).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        url = urlparse(self.path)
        if url.path == "/api/frames":
            q = [float(x) for x in parse_qs(url.query)["q"][0].split(",")]
            self._send(frames(np.asarray(q)))
        elif url.path == "/api/scene":
            self._send(scene_json())
        elif url.path == "/api/limits":
            self._send(pc.joint_limits().tolist())
        else:
            super().do_GET()

    def do_POST(self):
        if urlparse(self.path).path != "/api/plan":
            return self._send({"error": "unknown endpoint"}, 404)
        n = int(self.headers.get("Content-Length", 0))
        req = json.loads(self.rfile.read(n) or b"{}")
        self._send(plan(np.asarray(req["start"], float), np.asarray(req["goal"], float)))

    def log_message(self, fmt, *args):
        pass


def main():
    with http.server.ThreadingHTTPServer(("127.0.0.1", PORT), Handler) as srv:
        print(f"serving http://localhost:{PORT}/puma_control.html  (Ctrl+C to stop)")
        srv.serve_forever()


if __name__ == "__main__":
    sys.exit(main())
