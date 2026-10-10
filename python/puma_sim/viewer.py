"""Meshcat viewer for the PUMA 560. Geometry is built once; each pose only
updates transforms. Links turn red when the arm is in collision with a scene."""
import numpy as np
import meshcat
import meshcat.geometry as g

import puma_core as pc
from .scene import load_scene

LINK_RADIUS = 0.02
JOINT_RADIUS = 0.035
LINK_COLOR = 0x3366CC
COLLISION_COLOR = 0xDD2222
JOINT_COLOR = 0x222222
CAPSULE_COLOR = 0xFF8800
OBSTACLE_COLOR = 0x33AA55

# Must match LINK_RADII in include/puma/collision/link_model.hpp.
LINK_RADII = [0.08, 0.06, 0.06, 0.05, 0.04, 0.04]


def _rotation_from_y(direction):
    """Rotation that takes the local +y axis onto the unit vector `direction`."""
    u = np.array([0.0, 1.0, 0.0])
    c = float(np.dot(u, direction))
    axis = np.cross(u, direction)
    s = np.linalg.norm(axis)
    if s < 1e-12:
        return np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])
    k = axis / s
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + s * K + (1 - c) * (K @ K)


def _segment_matrix(p0, p1):
    """Transform that maps a unit cylinder (height 1, along local y) onto p0 -> p1."""
    d = p1 - p0
    length = np.linalg.norm(d)
    M = np.eye(4)
    if length < 1e-9:
        # Zero-length link (wrist joints with no offset): shrink it to nothing.
        M[:3, :3] = 1e-6 * np.eye(3)
        M[:3, 3] = p0
        return M
    M[:3, :3] = _rotation_from_y(d / length) @ np.diag([1.0, length, 1.0])
    M[:3, 3] = 0.5 * (p0 + p1)
    return M


class PumaViewer:
    def __init__(self, scene_path=None, open_browser=True):
        if scene_path is None:
            self.spheres = np.zeros((0, 4))
            self.boxes = np.zeros((0, 15))
        else:
            self.spheres, self.boxes = load_scene(scene_path)

        self.vis = meshcat.Visualizer()
        self.vis.delete()
        self._colliding = None  # unknown until the first set_q

        for i in range(6):
            self.vis[f"capsules/cap{i}"].set_object(
                g.Cylinder(1.0, LINK_RADII[i]),
                g.MeshLambertMaterial(color=CAPSULE_COLOR, transparent=True, opacity=0.25))
        for i in range(6):
            self.vis[f"links/link{i}"].set_object(
                g.Cylinder(1.0, LINK_RADIUS), g.MeshLambertMaterial(color=LINK_COLOR))
        for i in range(7):
            self.vis[f"joints/joint{i}"].set_object(
                g.Sphere(JOINT_RADIUS), g.MeshLambertMaterial(color=JOINT_COLOR))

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

        if open_browser:
            self.vis.open()

    def _paint_links(self, colliding):
        """Recolor the links only when the collision state changes."""
        color = COLLISION_COLOR if colliding else LINK_COLOR
        for i in range(6):
            self.vis[f"links/link{i}"].set_object(
                g.Cylinder(1.0, LINK_RADIUS), g.MeshLambertMaterial(color=color))
        self._colliding = colliding

    def set_q(self, q):
        """Draw the arm at joint vector q (radians, length 6)."""
        q = np.asarray(q, dtype=float)
        origins = pc.forward_all_frames(q)[:, :3, 3]
        caps = pc.link_capsules(q)  # shape (6, 2, 3)

        colliding = pc.in_collision(q, self.spheres, self.boxes)
        if colliding != self._colliding:
            self._paint_links(colliding)

        for i in range(6):
            self.vis[f"capsules/cap{i}"].set_transform(_segment_matrix(caps[i, 0], caps[i, 1]))
            self.vis[f"links/link{i}"].set_transform(_segment_matrix(origins[i], origins[i + 1]))
        for i in range(7):
            M = np.eye(4)
            M[:3, 3] = origins[i]
            self.vis[f"joints/joint{i}"].set_transform(M)
