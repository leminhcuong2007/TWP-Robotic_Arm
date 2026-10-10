# PUMA 560 Conventions

## Units
- Lengths in meters, angles in radians, unless a name says otherwise.
- Joint limits use radians. Degrees appear only in comments.

## Kinematic model
- Source: roboticstoolbox-python 1.4.4, `roboticstoolbox/models/DH/Puma560.py`.
- Convention: **standard Denavit-Hartenberg**.
- Per-link transform: `T_i = RotZ(theta_i) * TransZ(d_i) * TransX(a_i) * RotX(alpha_i)`,
  with `theta_i = q_i + theta_offset_i`. The offsets are all zero.
- Base frame is frame 0. Frame i is the output of link i, so frame 6 is the flange.
- The model includes a 26.45 in (0.67183 m) pedestal height, so the base sits at z = 0.67183 m above the mounting surface's zero.

| Link | a (m) | alpha (rad) | d (m) | qlim (rad) |
|------|---------|-------------|---------|-------------------|
| 1    | 0       | +pi/2       | 0.67183 | -2.7925 to 2.7925 |
| 2    | 0.4318  | 0           | 0       | -1.9199 to 1.9199 |
| 3    | 0.0203  | -pi/2       | 0.15005 | -2.3562 to 2.3562 |
| 4    | 0       | +pi/2       | 0.4318  | -4.6426 to 4.6426 |
| 5    | 0       | -pi/2       | 0       | -1.7453 to 1.7453 |
| 6    | 0       | 0           | 0       | -4.6426 to 4.6426 |

## Joint order and sign
- `q[0]` is joint 1 (base rotation), through `q[5]` for joint 6 (wrist roll).
- Positive rotation follows the right-hand rule about each joint's Z axis.
- Link lengths: the upper arm is 0.4318 m (a2). The forearm is 0.4318 m, stored in d4, not a3.

## Frames and poses
- A pose is a 4x4 homogeneous matrix: rotation in the top-left 3x3 block,
  position in the top-right 3x1 block, in the base frame.
- The bridge returns NumPy arrays in row-major order, the same order as the CSV in `tests/data/`.

## Analytic IK branches
- Four arm solutions (shoulder left/right, elbow up/down) and two wrist solutions
  (wrist flipped or not) give up to 8 candidates.
- Joints 4 and 6 span about 266 degrees, so one candidate can expand to several
  2*pi wraps. The solver returns all joint vectors within limits, so the count
  can exceed 8.
- At the wrist singularity (q5 = 0), joints 4 and 6 are coupled. The solver fixes
  q4 and solves q6, so the two individual values are one choice among many.

## Verification
- Forward kinematics matches an independent numpy implementation (`tools/export_reference.py`)
  to about 1e-12, and the toolbox to the same accuracy in Colab.
- Analytic IK round-trips for 5000 random poses.
