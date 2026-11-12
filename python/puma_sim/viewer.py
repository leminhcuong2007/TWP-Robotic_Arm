"""Meshcat viewer for the PUMA 560. Geometry is built once; each pose only
updates transforms. Links turn red when the arm is in collision with a scene.

Joint 1 is fixed: base disk, lower body, and upper ring. Link 2 sits on top of
joint 1 at z = 0.4 m and turns about the vertical z axis with q1. Joint 3 is a
plate in the xz plane of its own frame. It pivots about that frame's y axis with
q2, and its frame origin is at z = 0.2 m in the link 2 frame. All lengths are
converted from mm to m here. Pass show_sticks=False to hide the stick model.

Joint 4 is a plate in its own xz-plane frame, joined to joint 3 by a connector.
It turns about the connector axis (parallel to y) with q3.

The joint 3 plate uses matplotlib.tri for triangulation."""
import numpy as np
import meshcat
import meshcat.geometry as g
from matplotlib.path import Path
from matplotlib.tri import Triangulation

import puma_core as pc
from .scene import load_scene

LINK_RADIUS = 0.02
JOINT_RADIUS = 0.035
LINK_COLOR = 0x3366CC
COLLISION_COLOR = 0xDD2222
JOINT_COLOR = 0x222222
CAPSULE_COLOR = 0xFF8800
OBSTACLE_COLOR = 0x33AA55
JOINT1_COLOR = 0xB0B0B0
LINK2_COLOR = 0x8899AA
JOINT3_COLOR = 0xC08040
JOINT4_COLOR = 0x50A070
JOINT5_COLOR = 0xD0A030
JOINT6_COLOR = 0xB04070
JOINT7_COLOR = 0xB20370

# Must match LINK_RADII in include/puma/collision/link_model.hpp.
LINK_RADII = [0.08, 0.06, 0.06, 0.05, 0.04, 0.04]

# All measurements are in mm. MM converts them to m.
MM = 1e-3

# Joint 1 (fixed). Origin at the base of part 1.
BASE_DISK = {"r": 150 * MM, "z0": 0.0, "z1": 2 * MM}                 # world frame
LOWER_BODY = {"r": 75 * MM, "z0": 0.0, "z1": 400 * MM}               # fixed
UPPER_RING = {"r_in": 60 * MM, "r_out": 75 * MM,
              "z0": 400 * MM, "z1": 500 * MM}                        # fixed

# Link 2. Its frame origin sits at z = 400 mm in the base frame, on the axis of q1.
LINK2_ORIGIN_Z = 400 * MM
LINK2_PART1 = {"r": 60 * MM, "z0": 0.0, "z1": 100 * MM}              # z-axis cylinder
LINK2_PART2 = {"r": 75 * MM, "z0": 100 * MM, "z1": 200 * MM}         # z-axis cylinder
LINK2_PART3 = {"r": 75 * MM, "y0": -100 * MM, "y1": 300 * MM}        # y-axis cylinder
# Center of part 3 in the link 2 frame (x, z), in mm.
PART3_CENTER_XZ = (0.0, 200 * MM)

# Joint 3. Frame origin at (0, 0, 200 mm) in the link 2 frame, on the pivot axis.
# The plate is given in that frame: circle 1 centered at the origin, circle 2 at
# x = 500 mm (beginning position), thickness along y from 200 to 300 mm.
JOINT3_ORIGIN_Z = 200 * MM
PLATE = {
    "c1": (0.0, 0.0), "R1": 150 * MM, "h1": 75 * MM,
    "c2": (500 * MM, 0.0), "R2": 75 * MM, "h2": 50 * MM,
    "y0": 200 * MM, "y1": 300 * MM,
}
PLATE_SPACING = 10 * MM  # target triangle edge length for the plate mesh

# Joint 4. Local frame aligned with the global axes at the beginning position,
# origin at the midpoint of side AD (global (480, 160, 610) mm). The plate lies in
# the local x, z plane (z = local y) and is 40 mm thick along +y.
JOINT4_ORIGIN_IN_J3 = (480 * MM, 160 * MM, 10 * MM)   # joint 4 origin, joint 3 frame
JOINT4_PIVOT = (20 * MM, 0.0, -10 * MM)               # connector axis, joint 4 frame
JOINT4_THICKNESS = 40 * MM
# Blind hole on face BCC'B': axis perpendicular to the face, into the solid, centred on O
# (intersection of the diagonals of the face). Radius 10 mm, depth 40 mm.
JOINT4_HOLE = {"r": 10 * MM, "depth": 40 * MM}

# Joint 5. Local origin at the centre of the connector's upper surface, which is the centre O
# of the joint 4 hole. Ox points out of the hole, Oy up, Oz sideways (global -y at the start).
# In the joint 4 frame the origin is (450, 20, 100) mm: x of face BCC'B', thickness centre, v centre.
JOINT5_ORIGIN_IN_J4 = (450 * MM, 20 * MM, 100 * MM)
# Joint 5 axes expressed in the joint 4 frame: Ox -> +x, Oy -> +z, Oz -> -y.
JOINT5_AXES = np.array([[1.0, 0.0, 0.0, 0.0],
                        [0.0, 0.0, -1.0, 0.0],
                        [0.0, 1.0, 0.0, 0.0],
                        [0.0, 0.0, 0.0, 1.0]])
JOINT5_CONNECTOR = {"r": 10 * MM, "depth": 40 * MM}   # from x = -40 to 0 in joint 5 frame
JOINT5_CUT_HALF = 14 * MM                              # cut box 28 mm wide in y, centred (50 x 40 x 12, x z y)
JOINT5_BLOCK_X = 5 * MM                               # shape 1 and shape 2 depth along x
JOINT5_SHAPE2_HALF_Y = 17.5 * MM                      # shape 2 is 35 mm wide in y
JOINT5_HALF_Z = 20 * MM                               # 40 mm tall blocks, z from -20 to 20
JOINT5_PART3_R = 25 * MM
JOINT5_BORE_R = 10 * MM
# Axis of part 3 is local Oz at x = JOINT5_PART3_CX; the circle passes through the corners
# of shape 2 at x = 10 mm, where y = +/-17.5 mm.
JOINT5_PART3_CX = (10.0 + np.sqrt(25.0 ** 2 - 17.5 ** 2)) * MM
JOINT4_TRAPEZOID = [(0.0, 125.0), (450.0, 125.0), (450.0, 75.0), (0.0, -125.0)]  # A, B, C, D (mm)
# Connector from joint 3 to joint 4: r 25, along y from 200 to 300 mm, in the joint 3 frame.
CONNECTOR = {"r": 25 * MM, "y0": 200 * MM, "y1": 300 * MM, "xc": 500 * MM, "zc": 0.0}

# Joint 6. Its frame origin is at the centre of connector 5-6, in joint 5's frame at
# (27.8536, 0, 34) mm. Its axes match joint 5's: Ox6 = Ox5, Oy6 = Oz5, Oz6 = -Oy5.
JOINT6_ORIGIN_IN_J5 = (JOINT5_PART3_CX, 0.0, 0.0)

# Joint 7. Its frame origin is at the centre of the top of connector 6-7, in joint 6's frame. Its axes also match joint 6's: Ox7 = Ox6, Oy7 = Oy6, Oz7 = Oz6.
JOINT7_ORIGIN_IN_J5 = (JOINT5_PART3_CX, 0.0, 0.0)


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


def _rot_x(a):
    c, s = np.cos(a), np.sin(a)
    M = np.eye(4)
    M[1:3, 1:3] = [[c, -s], [s, c]]
    return M


def _rot_y(a):
    """Right-hand rotation about +y: x goes toward -z for positive a."""
    c, s = np.cos(a), np.sin(a)
    M = np.eye(4)
    M[0, 0], M[0, 2] = c, s
    M[2, 0], M[2, 2] = -s, c
    return M


def _rot_z(a):
    c, s = np.cos(a), np.sin(a)
    M = np.eye(4)
    M[0:2, 0:2] = [[c, -s], [s, c]]
    return M


def _trans_z(z):
    M = np.eye(4)
    M[2, 3] = z
    return M


def _solid_cylinder_local(r, z0, z1):
    """Transform that turns a unit meshcat cylinder (height 1, along local y)
    into a solid cylinder on the z axis, from z0 to z1, with radius r."""
    S = np.diag([r, z1 - z0, r, 1.0])
    T = np.eye(4)
    T[2, 3] = 0.5 * (z0 + z1)
    return T @ _rot_x(np.pi / 2) @ S


def _y_cylinder_local(r, y0, y1, xc, zc):
    """Transform for a solid cylinder along the y axis, from y0 to y1, with its
    axis at (x = xc, z = zc). The meshcat cylinder already lies along y."""
    S = np.diag([r, y1 - y0, r, 1.0])
    T = np.eye(4)
    T[0, 3] = xc
    T[1, 3] = 0.5 * (y0 + y1)
    T[2, 3] = zc
    return T @ S


def _ring_geometry(r_in, r_out, z0, z1, n=96):
    """Hollow cylinder (ring) as a triangle mesh. Faces are added in both
    windings, so the ring renders correctly from either side."""
    th = np.linspace(0.0, 2.0 * np.pi, n, endpoint=False)
    c, s = np.cos(th), np.sin(th)
    ob = np.column_stack([r_out * c, r_out * s, np.full(n, z0)])
    ot = np.column_stack([r_out * c, r_out * s, np.full(n, z1)])
    ib = np.column_stack([r_in * c, r_in * s, np.full(n, z0)])
    it = np.column_stack([r_in * c, r_in * s, np.full(n, z1)])
    V = np.vstack([ob, ot, ib, it])

    OB, OT, IB, IT = (np.arange(n) + k * n for k in range(4))
    i = np.arange(n)
    j = (i + 1) % n
    F = np.vstack([
        np.column_stack([OB[i], OB[j], OT[i]]), np.column_stack([OB[j], OT[j], OT[i]]),  # outer wall
        np.column_stack([IB[i], IT[i], IB[j]]), np.column_stack([IB[j], IT[j], IT[i]]),  # inner wall
        np.column_stack([OT[i], OT[j], IT[i]]), np.column_stack([OT[j], IT[j], IT[i]]),  # top
        np.column_stack([OB[i], IB[i], OB[j]]), np.column_stack([OB[j], IB[i], IB[j]]),  # bottom
    ])
    F = np.vstack([F, F[:, ::-1]])
    return g.TriangularMeshGeometry(V, F)


# ---- Joint 3 plate: 2D region in the (x, z) plane, with two holes ----

def _circle_points(c, r, n):
    th = np.linspace(0.0, 2.0 * np.pi, n, endpoint=False)
    return np.column_stack([c[0] + r * np.cos(th), c[1] + r * np.sin(th)])


def _hole_count(h, spacing):
    return max(16, int(np.ceil(2.0 * np.pi * h / spacing)))


def _convex_hull(P):
    """Counter-clockwise convex hull (monotone chain)."""
    pts = sorted(set(map(tuple, np.round(P, 12))))

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.array(lower[:-1] + upper[:-1])


def _subdivide(hull, spacing):
    """Points along the hull edges, at most `spacing` apart."""
    out = []
    n = len(hull)
    for i in range(n):
        p, q = hull[i], hull[(i + 1) % n]
        k = max(1, int(np.ceil(np.linalg.norm(q - p) / spacing)))
        for t in np.arange(k) / k:
            out.append(p + t * (q - p))
    return np.array(out)


def _dist_inside_hull(P, hull):
    """Signed distance from each point to the hull: positive inside, for a CCW hull."""
    A = hull
    E = np.roll(hull, -1, axis=0) - hull
    lens = np.linalg.norm(E, axis=1)
    cr = E[None, :, 0] * (P[:, 1, None] - A[None, :, 1]) - E[None, :, 1] * (P[:, 0, None] - A[None, :, 0])
    return (cr / lens[None, :]).min(axis=1)


def _seg_dist(P, Q, c):
    """Distance from point c to each segment P[k]-Q[k]."""
    d = Q - P
    den = np.maximum((d * d).sum(axis=1), 1e-30)
    t = np.clip(((c - P) * d).sum(axis=1) / den, 0.0, 1.0)
    closest = P + t[:, None] * d
    return np.linalg.norm(closest - c, axis=1)


def _plate_triangles(plate, spacing):
    """Triangulate the plate's (x, z) region with its two holes removed.
    Returns the points and the kept triangles (indices into the points)."""
    c1, R1, h1 = plate["c1"], plate["R1"], plate["h1"]
    c2, R2, h2 = plate["c2"], plate["R2"], plate["h2"]
    c1, c2 = np.asarray(c1, float), np.asarray(c2, float)

    # Outline: convex hull of the two outer circles (this includes the outer tangents).
    src = np.vstack([_circle_points(c1, R1, 720), _circle_points(c2, R2, 720)])
    hull = _convex_hull(src)
    outline = _subdivide(hull, spacing)

    n1, n2 = _hole_count(h1, spacing), _hole_count(h2, spacing)
    hole1 = _circle_points(c1, h1, n1)
    hole2 = _circle_points(c2, h2, n2)

    # Interior points on a grid, kept away from the outline and the holes.
    xmin, zmin = hull.min(axis=0)
    xmax, zmax = hull.max(axis=0)
    xs = np.arange(xmin + spacing, xmax, spacing)
    zs = np.arange(zmin + spacing, zmax, spacing)
    X, Z = np.meshgrid(xs, zs)
    grid = np.column_stack([X.ravel(), Z.ravel()])
    margin = 0.5 * spacing
    grid = grid[_dist_inside_hull(grid, hull) >= margin]
    grid = grid[(np.linalg.norm(grid - c1, axis=1) > h1 + margin) &
                (np.linalg.norm(grid - c2, axis=1) > h2 + margin)]

    pts = np.vstack([outline, hole1, hole2, grid])
    tri = Triangulation(pts[:, 0], pts[:, 1]).triangles

    P = pts[tri]  # (m, 3, 2)
    cr = (P[:, 1, 0] - P[:, 0, 0]) * (P[:, 2, 1] - P[:, 0, 1]) - \
         (P[:, 1, 1] - P[:, 0, 1]) * (P[:, 2, 0] - P[:, 0, 0])
    keep = np.abs(cr) * 0.5 > 1e-12

    centroid = P.mean(axis=1)
    keep &= np.linalg.norm(centroid - c1, axis=1) >= h1
    keep &= np.linalg.norm(centroid - c2, axis=1) >= h2

    # An edge may not cut through a hole. Boundary chords of the hole polygon
    # sit at h * cos(pi / n) from the center, so that is the limit.
    for c, h, n in ((c1, h1, n1), (c2, h2, n2)):
        limit = h * np.cos(np.pi / n) - 1e-12
        for k in range(3):
            keep &= _seg_dist(P[:, k], P[:, (k + 1) % 3], c) >= limit

    return pts, tri[keep]


def _plate_mesh(plate, spacing):
    """Joint 3 plate as a solid: the triangulated region extruded along y."""
    pts, tris = _plate_triangles(plate, spacing)
    n = len(pts)
    bottom = np.column_stack([pts[:, 0], np.full(n, plate["y0"]), pts[:, 1]])
    top = np.column_stack([pts[:, 0], np.full(n, plate["y1"]), pts[:, 1]])
    V = np.vstack([bottom, top])

    edges = np.sort(np.vstack([tris[:, [0, 1]], tris[:, [1, 2]], tris[:, [2, 0]]]), axis=1)
    uniq, counts = np.unique(edges, axis=0, return_counts=True)
    boundary = uniq[counts == 1]  # outline and hole edges, seen from one side only

    walls = []
    for a, b in boundary:
        walls.append([a, b, b + n])
        walls.append([a, b + n, a + n])
    F = np.vstack([tris, tris + n, np.array(walls, dtype=int)])
    F = np.vstack([F, F[:, ::-1]])
    return g.TriangularMeshGeometry(V, F)


def _trans_xyz(v):
    M = np.eye(4)
    M[:3, 3] = v
    return M


def _pivot_rot_y(a, p):
    """Rotation by a about the axis through point p, parallel to +y."""
    return _trans_xyz(p) @ _rot_y(a) @ _trans_xyz(-np.asarray(p, dtype=float))


def _joint4_outline(n_arc=360):
    """Outline (x, z) of joint 4 in its frame, in m: right trapezoid ABCD, plus the
    circular segment on side AD (centre (125/tan 75, 0), radius 125/sin 75, arc from D to A
    through the side away from the centre)."""
    A, B, C, D = [np.array(p, dtype=float) for p in JOINT4_TRAPEZOID]
    half = np.radians(75.0)
    cx = 125.0 / np.tan(half)
    R = 125.0 / np.sin(half)
    phi_a = np.arctan2(A[1], A[0] - cx)
    phi_d = np.arctan2(D[1], D[0] - cx) % (2.0 * np.pi)
    phis = np.linspace(phi_d, phi_a, n_arc)[1:-1]  # from D through 180 deg to A
    arc = np.column_stack([cx + R * np.cos(phis), R * np.sin(phis)])
    return np.vstack([A, B, C, D, arc]) * MM


def _rect_hole_triangles(u0, u1, v0, v1, cu, cv, r, spacing):
    """Triangles of the rectangle [u0, u1] x [v0, v1] with one circular hole at (cu, cv).
    Points: 4 corners, then the hole ring, then interior grid points.
    Returns (points, ring size, kept triangles)."""
    N = max(16, int(np.ceil(2.0 * np.pi * r / spacing)))
    ring = _circle_points((cu, cv), r, N)
    corners = np.array([[u0, v0], [u1, v0], [u1, v1], [u0, v1]], dtype=float)
    us = np.arange(u0 + spacing, u1, spacing)
    vs = np.arange(v0 + spacing, v1, spacing)
    U, Vg = np.meshgrid(us, vs)
    grid = np.column_stack([U.ravel(), Vg.ravel()])
    m = 0.5 * spacing
    ok = ((grid[:, 0] - u0 > m) & (u1 - grid[:, 0] > m) &
          (grid[:, 1] - v0 > m) & (v1 - grid[:, 1] > m) &
          (np.linalg.norm(grid - np.array([cu, cv]), axis=1) > r + m))
    grid = grid[ok]
    pts = np.vstack([corners, ring, grid])
    tri = Triangulation(pts[:, 0], pts[:, 1]).triangles
    P = pts[tri]
    cr = (P[:, 1, 0] - P[:, 0, 0]) * (P[:, 2, 1] - P[:, 0, 1]) - \
         (P[:, 1, 1] - P[:, 0, 1]) * (P[:, 2, 0] - P[:, 0, 0])
    keep = np.abs(cr) * 0.5 > 1e-14
    centre = np.array([cu, cv])
    keep &= np.linalg.norm(P.mean(axis=1) - centre, axis=1) >= r
    limit = r * np.cos(np.pi / N) - 1e-12
    for k in range(3):
        keep &= _seg_dist(P[:, k], P[:, (k + 1) % 3], centre) >= limit
    return pts, N, tri[keep]


def _joint4_mesh(spacing=2.5 * MM):
    """Joint 4 as a solid: the outline extruded along +y by the thickness, with a
    blind hole in face BCC'B'. The hole axis runs along -x from the face, is
    centred on O, and has radius and depth from JOINT4_HOLE."""
    poly = _joint4_outline()  # (n, 2): (x, v) with v = local y
    n = len(poly)
    T = JOINT4_THICKNESS
    x_face = JOINT4_TRAPEZOID[1][0] * MM          # face BCC'B' at x = 450 mm
    v_bc = sorted([JOINT4_TRAPEZOID[1][1] * MM, JOINT4_TRAPEZOID[2][1] * MM])  # C and B, v in mm
    cu, cv = 0.5 * T, 0.5 * (v_bc[0] + v_bc[1])  # O: thickness centre, v centre
    r, depth = JOINT4_HOLE["r"], JOINT4_HOLE["depth"]

    # Face BCC'B', in (thickness u, v) coordinates, with the hole removed.
    pts, N, tri = _rect_hole_triangles(0.0, T, v_bc[0], v_bc[1], cu, cv, r, spacing)

    # Outline vertices: bottom ring 0..n-1 (u = 0), top ring n..2n-1 (u = T).
    bottom = np.column_stack([poly[:, 0], np.zeros(n), poly[:, 1]])
    top = np.column_stack([poly[:, 0], np.full(n, T), poly[:, 1]])
    base = np.vstack([bottom, top])

    # Face corners map to the outline: (0, v0) = C, (T, v0) = C', (T, v1) = B', (0, v1) = B.
    corner_g = [2, n + 2, n + 1, 1]
    idx_map = np.concatenate([corner_g, 2 * n + np.arange(len(pts) - 4)])

    extra = pts[4:]  # hole ring first (N points), then the interior grid
    extra3 = np.column_stack([np.full(len(extra), x_face), extra[:, 0], extra[:, 1]])
    x_bottom = x_face - depth
    ring_b = np.column_stack([np.full(N, x_bottom), pts[4:4 + N, 0], pts[4:4 + N, 1]])
    base_ring_b = 2 * n + len(extra)
    centre_b = np.array([[x_bottom, cu, cv]])
    centre_idx = base_ring_b + N
    V = np.vstack([base, extra3, ring_b, centre_b])

    fan = np.array([[0, i, i + 1] for i in range(1, n - 1)])
    F_tb = np.vstack([fan, fan + n])

    walls = []
    for i in range(n):
        if i == 1:  # edge B-C is the face with the hole, not a plain wall
            continue
        j = (i + 1) % n
        walls.append([i, j, j + n])
        walls.append([i, j + n, i + n])
    F_walls = np.array(walls, dtype=int)

    F_face = idx_map[tri]

    hole_wall = []
    for k in range(N):
        k1 = (k + 1) % N
        a, b = 2 * n + k, 2 * n + k1
        c, d = base_ring_b + k1, base_ring_b + k
        hole_wall.append([a, b, c])
        hole_wall.append([a, c, d])
    F_hole_wall = np.array(hole_wall, dtype=int)

    F_hole_bottom = np.array([[centre_idx, base_ring_b + k, base_ring_b + (k + 1) % N]
                              for k in range(N)], dtype=int)

    F = np.vstack([F_tb, F_walls, F_face, F_hole_wall, F_hole_bottom])
    F = np.vstack([F, F[:, ::-1]])
    return g.TriangularMeshGeometry(V, F)


def _polygon_triangles(poly, spacing):
    """Triangulate a simple polygon (n, 2). Returns the points and the triangles inside it.
    Boundary points are sampled along each edge at about `spacing`."""
    path = Path(poly)
    pts_b = _subdivide(poly, spacing)
    xmin, ymin = poly.min(axis=0)
    xmax, ymax = poly.max(axis=0)
    xs = np.arange(xmin + spacing, xmax, spacing)
    ys = np.arange(ymin + spacing, ymax, spacing)
    X, Y = np.meshgrid(xs, ys)
    grid = np.column_stack([X.ravel(), Y.ravel()])
    grid = grid[path.contains_points(grid)]
    d = np.min(np.linalg.norm(grid[:, None, :] - pts_b[None, :, :], axis=2), axis=1)
    grid = grid[d > 0.5 * spacing]
    pts = np.vstack([pts_b, grid])
    tri = Triangulation(pts[:, 0], pts[:, 1]).triangles

    P = pts[tri]
    cr = (P[:, 1, 0] - P[:, 0, 0]) * (P[:, 2, 1] - P[:, 0, 1]) - \
         (P[:, 1, 1] - P[:, 0, 1]) * (P[:, 2, 0] - P[:, 0, 0])
    keep = np.abs(cr) * 0.5 > 1e-14
    cen = P.mean(axis=1)
    keep &= path.contains_points(cen)
    # Each edge must lie inside. Boundary edges sit on the outline, so each sample is
    # nudged slightly toward the triangle's centroid before the test.
    for k in range(3):
        A, B = P[:, k], P[:, (k + 1) % 3]
        for t in (0.25, 0.5, 0.75):
            Q = A + t * (B - A)
            Qn = Q + 1e-6 * (cen - Q)
            keep &= path.contains_points(Qn)
    return pts, tri[keep]


def _extrude_region_xy(poly, z0, z1, spacing):
    """A simple polygon in (x, y), triangulated and extruded along z from z0 to z1."""
    pts, tris = _polygon_triangles(poly, spacing)
    n = len(pts)
    bottom = np.column_stack([pts[:, 0], pts[:, 1], np.full(n, z0)])
    top = np.column_stack([pts[:, 0], pts[:, 1], np.full(n, z1)])
    V = np.vstack([bottom, top])
    edges = np.sort(np.vstack([tris[:, [0, 1]], tris[:, [1, 2]], tris[:, [2, 0]]]), axis=1)
    uniq, counts = np.unique(edges, axis=0, return_counts=True)
    boundary = uniq[counts == 1]
    walls = []
    for a, b in boundary:
        walls.append([a, b, b + n])
        walls.append([a, b + n, a + n])
    F = np.vstack([tris, tris + n, np.array(walls, dtype=int)])
    F = np.vstack([F, F[:, ::-1]])
    return g.TriangularMeshGeometry(V, F)


def _joint5_arm_polygon(n_out=80, n_in=40):
    """Part 3 arm of joint 5: the r 25 disk minus the r 10 bore, above y = 6 mm
    (the cut is 12 mm wide). An arch shape, simply connected. Returns (n, 2) in m, in (x, y)."""
    R, r, cx, d = JOINT5_PART3_R, JOINT5_BORE_R, JOINT5_PART3_CX, JOINT5_CUT_HALF
    wo = np.sqrt(R * R - d * d)
    wi = np.sqrt(r * r - d * d)
    th_o = np.linspace(np.arctan2(d, -wo), np.arctan2(d, wo), n_out)  # left -> right over the top
    th_i = np.linspace(np.arctan2(d, wi), np.arctan2(d, -wi), n_in)   # right -> left over the top
    outer = np.column_stack([cx + R * np.cos(th_o), R * np.sin(th_o)])
    inner = np.column_stack([cx + r * np.cos(th_i), r * np.sin(th_i)])
    return np.vstack([outer, inner])

def _box_with_through_hole_mesh(x0, x1, half_y, half_z, hole_r, spacing=2.5 * MM):
    """Box along x from x0 to x1, cross-section 2*half_y by 2*half_z, with a hole of
    radius hole_r along the x axis (y = z = 0) that goes all the way through."""
    pts, N, tris = _rect_hole_triangles(-half_y, half_y, -half_z, half_z, 0.0, 0.0,
                                        hole_r, spacing)
    n = len(pts)
    bottom = np.column_stack([np.full(n, x0), pts[:, 0], pts[:, 1]])
    top = np.column_stack([np.full(n, x1), pts[:, 0], pts[:, 1]])
    V = np.vstack([bottom, top])
    edges = np.sort(np.vstack([tris[:, [0, 1]], tris[:, [1, 2]], tris[:, [2, 0]]]), axis=1)
    uniq, counts = np.unique(edges, axis=0, return_counts=True)
    walls = []
    for a, b in uniq[counts == 1]:
        walls.append([a, b, b + n])
        walls.append([a, b + n, a + n])
    F = np.vstack([tris, tris + n, np.array(walls, dtype=int)])
    F = np.vstack([F, F[:, ::-1]])
    return g.TriangularMeshGeometry(V, F)


class PumaViewer:
    def __init__(self, scene_path=None, open_browser=True, show_sticks=True):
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

        self._add_joint1()
        self._add_link2()
        self._add_joint3()
        self._add_joint4()
        self._add_joint5()
        self._add_joint6()
        self._add_joint7()

        if not show_sticks:
            for name in ("links", "joints", "capsules"):
                self.vis[name].set_property("visible", False)

        if open_browser:
            self.vis.open()

    def _add_joint1(self):
        """Joint 1 is fixed. Its three parts never move, so each transform is set once."""
        self.vis["joint1/base_disk"].set_object(
            g.Cylinder(1.0, 1.0), g.MeshLambertMaterial(color=JOINT1_COLOR))
        self.vis["joint1/base_disk"].set_transform(
            _solid_cylinder_local(BASE_DISK["r"], BASE_DISK["z0"], BASE_DISK["z1"]))

        self.vis["joint1/lower_body"].set_object(
            g.Cylinder(1.0, 1.0), g.MeshLambertMaterial(color=JOINT1_COLOR))
        self.vis["joint1/lower_body"].set_transform(
            _solid_cylinder_local(LOWER_BODY["r"], LOWER_BODY["z0"], LOWER_BODY["z1"]))

        self.vis["joint1/upper_ring"].set_object(
            _ring_geometry(UPPER_RING["r_in"], UPPER_RING["r_out"],
                           UPPER_RING["z0"], UPPER_RING["z1"]),
            g.MeshLambertMaterial(color=JOINT1_COLOR))

    def _add_link2(self):
        """Link 2 parts. Their transforms are relative to the link 2 frame, which
        turns about the base z axis with q1. The frame origin is at z = 0.4 m."""
        self._link2_local = [
            _solid_cylinder_local(LINK2_PART1["r"], LINK2_PART1["z0"], LINK2_PART1["z1"]),
            _solid_cylinder_local(LINK2_PART2["r"], LINK2_PART2["z0"], LINK2_PART2["z1"]),
            _y_cylinder_local(LINK2_PART3["r"], LINK2_PART3["y0"], LINK2_PART3["y1"],
                              PART3_CENTER_XZ[0], PART3_CENTER_XZ[1]),
        ]
        names = ["link2/part1", "link2/part2", "link2/part3"]
        for name in names:
            self.vis[name].set_object(
                g.Cylinder(1.0, 1.0), g.MeshLambertMaterial(color=LINK2_COLOR))

    def _add_joint3(self):
        """Joint 3 plate. The mesh is built in the joint 3 frame, so only the frame
        transform changes with q1 and q2."""
        self.vis["joint3/plate"].set_object(
            _plate_mesh(PLATE, PLATE_SPACING), g.MeshLambertMaterial(color=JOINT3_COLOR))

    def _add_joint4(self):
        """Joint 4 plate, built in the joint 4 frame. The connector is fixed to
        joint 3, so its local transform is computed once here."""
        self.vis["joint4/plate"].set_object(
            _joint4_mesh(), g.MeshLambertMaterial(color=JOINT4_COLOR))
        self._connector_local = _y_cylinder_local(
            CONNECTOR["r"], CONNECTOR["y0"], CONNECTOR["y1"], CONNECTOR["xc"],CONNECTOR["zc"])
        self.vis["joint3/connector"].set_object(
            g.Cylinder(1.0, 1.0), g.MeshLambertMaterial(color=JOINT3_COLOR))

    def _add_joint5(self):
        """Joint 5 in its own frame. The cut block is 50 (x) x 40 (y) x 12 (z) mm, centred on
        the frame, so the slot is |z| < 6 mm. Shape 2 and part 3 split into an upper and a
        lower arm. Part 3 keeps its r 10 bore, so each arm is a tube."""
        c = JOINT5_CONNECTOR
        conn_local = (_trans_xyz([-c["depth"] / 2, 0.0, 0.0]) @ _rot_z(-np.pi / 2)
                      @ np.diag([c["r"], c["depth"], c["r"], 1.0]))
        s1 = JOINT5_BLOCK_X
        h = JOINT5_HALF_Z                      # 20 mm: blocks and part 3 span z from -20 to 20
        cut = JOINT5_CUT_HALF                  # 6 mm: slot is |z| < 6
        arm_z = 0.5 * (cut + h)                # centre of each shape 2 arm
        arm_h = h - cut                        # height of each arm
        cx = JOINT5_PART3_CX
        ring_top = _ring_geometry(JOINT5_BORE_R, JOINT5_PART3_R, cut, h)
        ring_bottom = _ring_geometry(JOINT5_BORE_R, JOINT5_PART3_R, -h, -cut)
        self._j5 = [
            ("joint5/connector", g.Cylinder(1.0, 1.0), conn_local),
            ("joint5/shape1", g.Box([s1, 40 * MM, 2 * h]),
             _trans_xyz([0.5 * s1, 0.0, 0.0])),
            ("joint5/shape2_top", g.Box([s1, 2 * JOINT5_SHAPE2_HALF_Y, arm_h]),
             _trans_xyz([1.5 * s1, 0.0, arm_z])),
            ("joint5/shape2_bottom", g.Box([s1, 2 * JOINT5_SHAPE2_HALF_Y, arm_h]),
             _trans_xyz([1.5 * s1, 0.0, -arm_z])),
            ("joint5/part3_top", ring_top, _trans_xyz([cx, 0.0, 0.0])),
            ("joint5/part3_bottom", ring_bottom, _trans_xyz([cx, 0.0, 0.0])),
        ]
        for name, geom, _ in self._j5:
            self.vis[name].set_object(geom, g.MeshLambertMaterial(color=JOINT5_COLOR))

    def _add_joint6(self):
        """
        Joint 6 in its own frame: connector 5-6 (r 25, along Oy), two r 10 bosses, and the link box (40 x 28 x 30 mm) with a r 7.5 through hole along Ox.
        """
        hy = 14 * MM
        boss = 6 * MM
        self._j6 = [
            ("joint6/connector", g.Cylinder(1.0, 1.0),
            _y_cylinder_local(25 * MM, -hy, hy, 0.0, 0.0)),
            ("joint6/boss_plus", g.Cylinder(1.0, 1.0),
            _y_cylinder_local(10 * MM, hy, hy + boss, 0.0, 0.0)),
            ("joint6/boss_minus", g.Cylinder(1.0, 1.0),
            _y_cylinder_local(10 * MM, -hy - boss, -hy, 0.0, 0.0)),
            ("joint6/link", _box_with_through_hole_mesh(0.0, 40 * MM, hy, 15 * MM, 7.5 * MM),
            np.eye(4)),
        ]
        for name, geom, _ in self._j6:
            self.vis[name].set_object(geom, g.MeshLambertMaterial(color=JOINT6_COLOR))

    def _add_joint7(self):
        """
        Joint 7 in its own frame.
        """
        width = 7.5 * MM
        self._j7 = [
            ("joint7/connector", g.Cylinder(1.0,1.0), width),
            ("joint7/hand", g.Box([width, width, 5*MM]),)
        ]
        for name, geom, _ in self._j6:
            self.vis[name].set_object(geom, g.MeshLambertMaterial(color=JOINT7_COLOR))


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

        # Link 2 turns about the base z axis with q1. Its frame sits at z = 0.4 m.
        link2_tf = _trans_z(LINK2_ORIGIN_Z) @ _rot_z(q[0])
        for name, local in zip(["link2/part1", "link2/part2", "link2/part3"], self._link2_local):
            self.vis[name].set_transform(link2_tf @ local)

        # Joint 3 frame: origin on the pivot axis, rotating about its y axis with q2.
        joint3_tf = link2_tf @ _trans_z(JOINT3_ORIGIN_Z) @ _rot_y(q[1])
        self.vis["joint3/plate"].set_transform(joint3_tf)
        self.vis["joint3/connector"].set_transform(joint3_tf @ self._connector_local)

        # Joint 4 frame: fixed to joint 3 at its origin, turning about the connector
        # axis (parallel to y through the joint 4 pivot) with q3.
        joint4_tf = joint3_tf @ _trans_xyz(JOINT4_ORIGIN_IN_J3) @ _pivot_rot_y(q[2], JOINT4_PIVOT)
        self.vis["joint4/plate"].set_transform(joint4_tf)

        # Joint 5 frame: fixed to joint 4 at the connector, turning about its Ox (the
        # connector axis) with q4.
        joint5_tf = (joint4_tf @ _trans_xyz(JOINT5_ORIGIN_IN_J4) @ JOINT5_AXES
                     @ _rot_x(q[3]))
        for name, _, local in self._j5:
            self.vis[name].set_transform(joint5_tf @ local)

        # Joint 6 frame: fixed to joint 5 at its origin, turning about Oy with q5.
        joint6_tf = (joint5_tf @ _trans_xyz(JOINT6_ORIGIN_IN_J5) @ JOINT5_AXES
                     @ _rot_y(q[4]))
        for name, _, local in self._j6:
            self.vis[name].set_transform(joint6_tf @ local)

        for i in range(6):
            self.vis[f"capsules/cap{i}"].set_transform(_segment_matrix(caps[i, 0], caps[i, 1]))
            self.vis[f"links/link{i}"].set_transform(_segment_matrix(origins[i], origins[i + 1]))
        for i in range(7):
            M = np.eye(4)
            M[:3, 3] = origins[i]
            self.vis[f"joints/joint{i}"].set_transform(M)