"""Shared geometry of the measured PUMA 560.

The viewer draws from this file, and tools/gen_collision_parts.py turns it into the collision
model for the C++ core. Change a dimension here and both follow.

Units: meters and radians. Dimensions are written in mm and converted with MM.
"""
import numpy as np

MM = 1e-3
N_SEG = 32  # segments per circle. Radii are inflated so each polygon contains its circle.

# Joint 1 (fixed), origin at the base of part 1.
BASE_DISK = {"r": 150 * MM, "z0": 0.0, "z1": 2 * MM}                 # world frame
LOWER_BODY = {"r": 75 * MM, "z0": 0.0, "z1": 400 * MM}               # fixed
UPPER_RING = {"r_in": 60 * MM, "r_out": 75 * MM,
              "z0": 400 * MM, "z1": 500 * MM}                        # fixed

# Link 2 (turns with q1 about the base z axis). Frame origin at z = 400 mm.
LINK2_ORIGIN_Z = 400 * MM
LINK2_PART1 = {"r": 60 * MM, "z0": 0.0, "z1": 100 * MM}              # z-axis cylinder
LINK2_PART2 = {"r": 75 * MM, "z0": 100 * MM, "z1": 200 * MM}         # z-axis cylinder
LINK2_PART3 = {"r": 75 * MM, "y0": -100 * MM, "y1": 300 * MM}        # y-axis cylinder
PART3_CENTER_XZ = (0.0, 200 * MM)

# Joint 3 (turns with q2 about its y axis). Frame origin at z = 200 mm in the link 2 frame.
JOINT3_ORIGIN_Z = 200 * MM
PLATE = {
    "c1": (0.0, 0.0), "R1": 150 * MM, "h1": 75 * MM,
    "c2": (500 * MM, 0.0), "R2": 75 * MM, "h2": 50 * MM,
    "y0": 200 * MM, "y1": 300 * MM,
}
PLATE_SPACING = 10 * MM  # used by the viewer's mesh
CONNECTOR = {"r": 25 * MM, "y0": 200 * MM, "y1": 300 * MM, "xc": 500 * MM, "zc": 0.0}

# Joint 4 (turns with q3 about the connector axis). Local frame aligned with the global axes
# at the beginning position, origin at the midpoint of side AD.
JOINT4_ORIGIN_IN_J3 = (480 * MM, 160 * MM, 10 * MM)
JOINT4_PIVOT = (20 * MM, 0.0, -10 * MM)
JOINT4_THICKNESS = 40 * MM
JOINT4_HOLE = {"r": 10 * MM, "depth": 40 * MM}
JOINT4_TRAPEZOID = [(0.0, 125.0), (450.0, 125.0), (450.0, 75.0), (0.0, -125.0)]  # A, B, C, D (mm)

# Joint 5 (turns with q4 about its Ox axis). Origin at the connector's upper surface.
JOINT5_ORIGIN_IN_J4 = (450 * MM, 20 * MM, 100 * MM)
JOINT5_AXES = np.array([[1.0, 0.0, 0.0, 0.0],
                        [0.0, 0.0, -1.0, 0.0],
                        [0.0, 1.0, 0.0, 0.0],
                        [0.0, 0.0, 0.0, 1.0]])
JOINT5_CONNECTOR = {"r": 10 * MM, "depth": 40 * MM}   # from x = -40 to 0
JOINT5_CUT_HALF = 14 * MM                              # slot is |z| < 14 mm
JOINT5_BLOCK_X = 5 * MM
JOINT5_SHAPE2_HALF_Y = 17.5 * MM
JOINT5_HALF_Z = 20 * MM
JOINT5_PART3_R = 25 * MM
JOINT5_BORE_R = 10 * MM
JOINT5_PART3_CX = (10.0 + np.sqrt(25.0 ** 2 - 17.5 ** 2)) * MM

# Joint 6 (turns with q5 about Oy) and joint 7 (turns with q6 about Ox).
JOINT6_ORIGIN_IN_J5 = (JOINT5_PART3_CX, 0.0, 0.0)
JOINT7_ORIGIN_IN_J6 = (40 * MM, 0.0, 0.0)
JOINT6_HY = 14 * MM
JOINT6_BOSS = 6 * MM
JOINT7_R = 7.5 * MM
JOINT7_L = 40 * MM
JOINT7_CUBE = 7.5 * MM
JOINT6_R = 25 * MM                 # connector 5-6 radius
JOINT6_BOSS_R = 10 * MM            # boss radius
JOINT6_LINK_L = 40 * MM            # link box length along Ox
JOINT6_LINK_HZ = 15 * MM           # link box half-height along z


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


def _trans_xyz(v):
    M = np.eye(4)
    M[:3, 3] = v
    return M


def _pivot_rot_y(a, p):
    """Rotation by a about the axis through point p, parallel to +y."""
    return _trans_xyz(p) @ _rot_y(a) @ _trans_xyz(-np.asarray(p, dtype=float))


def forward_joint_frames(q):
    """Frames for joints 3 to 7 in the base frame, q = (q1..q6)."""
    link2 = _trans_z(LINK2_ORIGIN_Z) @ _rot_z(q[0])
    joint3 = link2 @ _trans_z(JOINT3_ORIGIN_Z) @ _rot_y(q[1])
    joint4 = joint3 @ _trans_xyz(JOINT4_ORIGIN_IN_J3) @ _pivot_rot_y(q[2], JOINT4_PIVOT)
    joint5 = joint4 @ _trans_xyz(JOINT5_ORIGIN_IN_J4) @ JOINT5_AXES @ _rot_x(q[3])
    joint6 = joint5 @ _trans_xyz(JOINT6_ORIGIN_IN_J5) @ JOINT5_AXES @ _rot_y(q[4])
    joint7 = joint6 @ _trans_xyz(JOINT7_ORIGIN_IN_J6) @ _rot_x(q[5])
    return {"joint3": joint3, "joint4": joint4, "joint5": joint5,
            "joint6": joint6, "joint7": joint7}


def measured_frame(name, q):
    """Measured frame in the base frame: 'world', 'link2', or 'joint3' to 'joint7'."""
    q = np.asarray(q, dtype=float)
    if name == "world":
        return np.eye(4)
    if name == "link2":
        return _trans_z(LINK2_ORIGIN_Z) @ _rot_z(q[0])
    return forward_joint_frames(q)[name]


# ---- collision parts --------------------------------------------------------

def _circle(c, r, n=N_SEG):
    """n points around a circle of radius r, inflated so the polygon contains the circle."""
    rr = r / np.cos(np.pi / n)
    th = np.linspace(0.0, 2.0 * np.pi, n, endpoint=False)
    return np.column_stack([c[0] + rr * np.cos(th), c[1] + rr * np.sin(th)])


def _cyl(axis, r, lo, hi, c):
    """Points of a solid cylinder on a local axis, from lo to hi. c is the centre in the two
    other coordinates: (x, y) for z, (x, z) for y, (y, z) for x."""
    ring = _circle(c, r)
    n = len(ring)
    out = []
    for t in (lo, hi):
        if axis == "z":
            out.append(np.column_stack([ring, np.full(n, t)]))
        elif axis == "y":
            out.append(np.column_stack([ring[:, 0], np.full(n, t), ring[:, 1]]))
        else:
            out.append(np.column_stack([np.full(n, t), ring[:, 0], ring[:, 1]]))
    return np.vstack(out)


def _box(center, half):
    c, h = np.asarray(center, dtype=float), np.asarray(half, dtype=float)
    corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    return corners * h + c


def _plate3_points():
    """Joint 3 plate: convex hull of the two circles in the xz plane, extruded along y."""
    ring = np.vstack([_circle(PLATE["c1"], PLATE["R1"]), _circle(PLATE["c2"], PLATE["R2"])])
    n = len(ring)
    return np.vstack([np.column_stack([ring[:, 0], np.full(n, y), ring[:, 1]])
                      for y in (PLATE["y0"], PLATE["y1"])])


def _joint4_outline(n_arc=90):
    """Outline (x, v) of joint 4 in m: right trapezoid ABCD plus the circular segment on AD."""
    A, B, C, D = [np.array(p, dtype=float) for p in JOINT4_TRAPEZOID]
    half = np.radians(75.0)
    cx = 125.0 / np.tan(half)
    R = 125.0 / np.sin(half)
    phi_a = np.arctan2(A[1], A[0] - cx)
    phi_d = np.arctan2(D[1], D[0] - cx) % (2.0 * np.pi)
    phis = np.linspace(phi_d, phi_a, n_arc)[1:-1]
    arc = np.column_stack([cx + R * np.cos(phis), R * np.sin(phis)])
    return np.vstack([A, B, C, D, arc]) * MM


def _plate4_points():
    """Joint 4 plate in its frame: outline extruded from thickness 0 to 40 mm (solid, hole filled)."""
    poly = _joint4_outline()
    n = len(poly)
    return np.vstack([np.column_stack([poly[:, 0], np.full(n, u), poly[:, 1]])
                      for u in (0.0, JOINT4_THICKNESS)])


def collision_pieces():
    """Every part of the arm as (name, link, frame, points). Points are in the coordinates of
    the measured frame, in m. Ordered by link, which the C++ checker relies on."""
    L = []

    def add(name, link, frame, pts):
        L.append((name, link, frame, np.asarray(pts, dtype=float)))

    # link 0: base and joint 1 (fixed)
    add("base disk", 0, "world", _cyl("z", BASE_DISK["r"], BASE_DISK["z0"], BASE_DISK["z1"], (0, 0)))
    add("joint 1 body", 0, "world", _cyl("z", LOWER_BODY["r"], LOWER_BODY["z0"], LOWER_BODY["z1"], (0, 0)))
    add("joint 1 ring (bore filled)", 0, "world",
        _cyl("z", UPPER_RING["r_out"], UPPER_RING["z0"], UPPER_RING["z1"], (0, 0)))

    # link 1: link 2
    add("link 2 part 1", 1, "link2", _cyl("z", LINK2_PART1["r"], LINK2_PART1["z0"], LINK2_PART1["z1"], (0, 0)))
    add("link 2 part 2", 1, "link2", _cyl("z", LINK2_PART2["r"], LINK2_PART2["z0"], LINK2_PART2["z1"], (0, 0)))
    add("link 2 part 3", 1, "link2",
        _cyl("y", LINK2_PART3["r"], LINK2_PART3["y0"], LINK2_PART3["y1"], PART3_CENTER_XZ))

    # link 2: joint 3 plate and connector 3-4 (both turn with q2)
    add("joint 3 plate (holes filled)", 2, "joint3", _plate3_points())
    add("connector 3-4", 2, "joint3",
        _cyl("y", CONNECTOR["r"], CONNECTOR["y0"], CONNECTOR["y1"], (CONNECTOR["xc"], CONNECTOR["zc"])))

    # link 3: joint 4 plate (turns with q3)
    add("joint 4 plate (hole filled)", 3, "joint4", _plate4_points())

    # link 4: joint 5 blocks, arms and connector 4-5 (turn with q4)
    h, cut, sx = JOINT5_HALF_Z, JOINT5_CUT_HALF, JOINT5_BLOCK_X
    arm_z, arm_h = 0.5 * (cut + h), h - cut
    add("joint 5 shape 1", 4, "joint5", _box((0.5 * sx, 0, 0), (0.5 * sx, 20 * MM, h)))
    add("joint 5 shape 2 top", 4, "joint5",
        _box((1.5 * sx, 0, arm_z), (0.5 * sx, JOINT5_SHAPE2_HALF_Y, 0.5 * arm_h)))
    add("joint 5 shape 2 bottom", 4, "joint5",
        _box((1.5 * sx, 0, -arm_z), (0.5 * sx, JOINT5_SHAPE2_HALF_Y, 0.5 * arm_h)))
    add("joint 5 part 3 top (bore filled)", 4, "joint5",
        _cyl("z", JOINT5_PART3_R, cut, h, (JOINT5_PART3_CX, 0)))
    add("joint 5 part 3 bottom (bore filled)", 4, "joint5",
        _cyl("z", JOINT5_PART3_R, -h, -cut, (JOINT5_PART3_CX, 0)))
    c = JOINT5_CONNECTOR
    add("connector 4-5", 4, "joint5", _cyl("x", c["r"], -c["depth"], 0.0, (0, 0)))

    # link 5: joint 6 connector, bosses and link box (turn with q5); joint 7 (turns with q6)
    hy, boss = JOINT6_HY, JOINT6_BOSS
    add("connector 5-6", 5, "joint6", _cyl("y", JOINT6_R, -hy, hy, (0, 0)))
    add("boss plus", 5, "joint6", _cyl("y", JOINT6_BOSS_R, hy, hy + boss, (0, 0)))
    add("boss minus", 5, "joint6", _cyl("y", JOINT6_BOSS_R, -hy - boss, -hy, (0, 0)))
    add("link 6-7 box (hole filled)", 5, "joint6", _box((JOINT6_LINK_L / 2, 0, 0), (JOINT6_LINK_L / 2, hy, JOINT6_LINK_HZ)))
    add("connector 6-7", 5, "joint7", _cyl("x", JOINT7_R, -JOINT7_L, 0.0, (0, 0)))
    add("hand", 5, "joint7", _box((-JOINT7_L - JOINT7_CUBE / 2, 0, 0), (JOINT7_CUBE / 2,) * 3))
    return L