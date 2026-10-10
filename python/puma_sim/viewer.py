"""Meshcat viewer for the PUMA 560. Geometry is built once; each pose only
updates transforms. Frame origins come from puma_core, so the drawing uses
the same math as the core."""
import numpy as np
import meshcat
import meshcat.geometry as g

import puma_core as pc

LINK_RADIUS = 0.02
JOINT_RADIUS = 0.035
LINK_COLOR = 0x3366CC
JOINT_COLOR = 0x222222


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
        # Zero-length link (e.g. wrist joints with no offset): hide it.
        M[:3, :3] = 1e-6 * np.eye(3)
        M[:3, 3] = p0
        return M
    M[:3, :3] = _rotation_from_y(d / length) @ np.diag([1.0, length, 1.0])
    M[:3, 3] = 0.5 * (p0 + p1)
    return M


class PumaViewer:
    def __init__(self, open_browser=True):
        self.vis = meshcat.Visualizer()
        self.vis.delete()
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
        origins = pc.forward_all_frames(np.asarray(q, dtype=float))[:, :3, 3]
        for i in range(6):
            self.vis[f"links/link{i}"].set_transform(_segment_matrix(origins[i], origins[i + 1]))
        for i in range(7):
            M = np.eye(4)
            M[:3, 3] = origins[i]
            self.vis[f"joints/joint{i}"].set_transform(M)
