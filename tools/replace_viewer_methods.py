import ast
import pathlib
import shutil
import sys

p = pathlib.Path("python/puma_sim/viewer.py")
src = p.read_text(encoding="utf-8")
tree = ast.parse(src)

cls = next((n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "PumaViewer"), None)
if cls is None:
    sys.exit("PumaViewer not found")

REPLACE = {
    "__init__": '''    def __init__(self, scene_path=None, open_browser=True):
        if scene_path is None:
            self.spheres = np.zeros((0, 4))
            self.boxes = np.zeros((0, 15))
        else:
            self.spheres, self.boxes = load_scene(scene_path)

        self.vis = meshcat.Visualizer()
        self.vis.delete()
        self._colliding = None
        self._meshes = {}      # name -> (geometry, normal colour)
        self._placements = {}  # name -> last 4x4 transform

        for i, row in enumerate(self.spheres):
            self.vis[f"obstacles/sphere{i}"].set_object(
                g.Sphere(row[3]),
                g.MeshLambertMaterial(color=OBSTACLE_COLOR, transparent=True, opacity=0.6))
            M = np.eye(4)
            M[:3, 3] = row[:3]
            self.vis[f"obstacles/sphere{i}"].set_transform(M)

        for i, row in enumerate(self.boxes):
            self.vis[f"obstacles/box{i}"].set_object(
                g.Box(2.0 * row[12:15]),
                g.MeshLambertMaterial(color=OBSTACLE_COLOR, transparent=True, opacity=0.6))
            M = np.eye(4)
            M[:3, :3] = row[3:12].reshape(3, 3)
            M[:3, 3] = row[:3]
            self.vis[f"obstacles/box{i}"].set_transform(M)

        self._add_joint1()
        self._add_link2()
        self._add_joint3()
        self._add_joint4()
        self._add_joint5()
        self._add_joint6()
        self._add_joint7()

        self.set_q(np.array([0.0, np.pi / 2, -np.pi / 2, 0.0, 0.0, 0.0]))
        if open_browser:
            self.vis.open()
''',
    "_put": '''    def _put(self, name, geom, color):
        """Create a mesh part and remember its geometry and normal colour."""
        self._meshes[name] = (geom, color)
        self.vis[name].set_object(geom, g.MeshLambertMaterial(color=color))
''',
    "_move": '''    def _move(self, name, tf):
        """Place a mesh part and remember its transform."""
        self._placements[name] = tf
        self.vis[name].set_transform(tf)
''',
    "_paint_links": '''    def _paint_links(self, colliding):
        """Recolour every mesh part red in collision and restore its placement."""
        for name, (geom, color) in self._meshes.items():
            shade = COLLISION_COLOR if colliding else color
            self.vis[name].set_object(geom, g.MeshLambertMaterial(color=shade))
            if name in self._placements:
                self.vis[name].set_transform(self._placements[name])
        self._colliding = colliding
''',
    "set_q": '''    def set_q(self, q):
        """Draw the arm at joint vector q (radians, length 6)."""
        q = np.asarray(q, dtype=float)

        colliding = pc.in_collision(q, self.spheres, self.boxes)
        if colliding != self._colliding:
            self._paint_links(colliding)

        F = forward_joint_frames(q)
        link2_tf = _trans_z(LINK2_ORIGIN_Z) @ _rot_z(q[0])
        for name, local in zip(["link2/part1", "link2/part2", "link2/part3"], self._link2_local):
            self._move(name, link2_tf @ local)

        self._move("joint3/plate", F["joint3"])
        self._move("joint3/connector", F["joint3"] @ self._connector_local)
        self._move("joint4/plate", F["joint4"])

        for name, _, local in self._j5:
            self._move(name, F["joint5"] @ local)
        for name, _, local in self._j6:
            self._move(name, F["joint6"] @ local)
        for name, _, local in self._j7:
            self._move(name, F["joint7"] @ local)
''',
}
DROP = {"hide_mesh"}

edits = []
for node in cls.body:
    if isinstance(node, ast.FunctionDef):
        if node.name in REPLACE:
            edits.append((node.lineno, node.end_lineno, REPLACE.pop(node.name)))
        elif node.name in DROP:
            edits.append((node.lineno, node.end_lineno, ""))

if REPLACE:
    sys.exit(f"methods not found in PumaViewer: {sorted(REPLACE)}. File not changed.")

lines = src.splitlines(keepends=True)
for start, end, text in sorted(edits, reverse=True):
    lines[start - 1:end] = [text] if text else []

shutil.copy(p, p.with_suffix(".py.bak"))
p.write_text("".join(lines), encoding="utf-8")
print(f"viewer.py updated: {len(edits)} methods replaced or removed. Backup: viewer.py.bak")