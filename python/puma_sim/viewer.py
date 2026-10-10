"""Meshcat viewer for the PUMA 560. Geometry is built once; each pose only
updates transforms. Frame origins and capsule endpoints come from puma_core,
so the drawing uses the same math as the core."""
import numpy as np
import meshcat
import meshcat.geometry as g

import puma_core as pc

LINK_RADIUS = 0.02
JOINT_RADIUS = 0.035
LINK_COLOR = 0x3366CC
JOINT_COLOR = 0x222222
CAPSULE_COLOR = 0xFF8800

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


def _segment_matrix(p0, p1, radius_scale=1.0):
    """Transform that maps a unit cylinder (height 1, along local y) onto p0 -> p1.
    radius_scale multiplies the cylinder's radius, for drawing capsules."""
    d = p1 - p0
    length = np.linalg.norm(d)
    M = np.eye(4)
    if length < 1e-9:
        # Zero-length link (wrist joints with no offset): shrink it to nothing.
        M[:3, :3] = 1e-6 * np.eye(3)
        M[:3, 3] = p0
        return M
    M[:3, :3] = _rotation_from_y(d / length) @ np.diag([radius_scale, length, radius_scale])
    M[:3, 3] = 0.5 * (p0 + p1)
    return M


class PumaViewer:
    def __init__(self, open_browser=True):
        self.vis = meshcat.Visualizer()
        self.vis.delete()
        for i in range(6):
            # Capsule shell: transparent, drawn at the collision radius.
            # Drawn first so the solid link renders on top.
            self.vis[f"capsules/cap{i}"].set_object(
                g.Cylinder(1.0, LINK_RADII[i]),
                g.MeshLambertMaterial(color=CAPSULE_COLOR, transparent=True, opacity=0.25))
        for i in range(6):
            self.vis[f"links/link{i}"].set_object(
                g.Cylinder(1.0, LINK_RADIUS), g.MeshLambertMaterial(color=LINK_COLOR))
        for i in range(7):
            self.vis[f"joints/joint{i}"].set_object(
                g.Sphere(JOINT_RADIUS), g.MeshLambertMaterial(color=JOINT_COLOR))
        if open_browser:
            self.vis.open()

    def set_q(self, q):
        """Draw the arm at joint vector q (radians, length 6)."""
        q = np.asarray(q, dtype=float)
        origins = pc.forward_all_frames(q)[:, :3, 3]
        caps = pc.link_capsules(q)  # shape (6, 2, 3): endpoints a, b per link
        for i in range(6):
            self.vis[f"capsules/cap{i}"].set_transform(_segment_matrix(caps[i, 0], caps[i, 1]))
            self.vis[f"links/link{i}"].set_transform(_segment_matrix(origins[i], origins[i + 1]))
        for i in range(7):
            M = np.eye(4)
            M[:3, 3] = origins[i]
            self.vis[f"joints/joint{i}"].set_transform(M)
