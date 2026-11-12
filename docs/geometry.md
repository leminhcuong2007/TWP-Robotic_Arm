# PUMA 560 geometry for collision modeling

Units: meters in code. Drawing values are in inches (1 in = 0.0254 m).

Sources:
- **Drawing**: dimensioned Unimate PUMA 560 drawing (inches), as used on the vlabs page.
- **Toolbox**: kinematic parameters in `roboticstoolbox/models/DH/Puma560.py` (1.4.4).
- **Estimated**: my judgement from the drawing's proportions. These are not measured
  and must be replaced if real dimensions become available.

## Kinematic dimensions (already in `dh.hpp`)

Joint 1:
 | Component | Frame | Length along link (mm) | Width (mm) | Depth (mm) | Status |
 |---|---|---|---|---|---|
-| Base plate | world | 431.8 (x) | 406.4 (y) | 38.1 (z) | Drawing for footprint, height **estimated** |
+| Base disk | world | 300 (dia.) | 300 (dia.) | 2 (z) | **Measured**: solid cylinder, r 150, z 0 to 2; static, does not rotate |
 | Pedestal column | world | 671.83 (z, to shoulder) | 150 | 150 | Column width **estimated**; 150 is ambiguous (see below) |
-| Shoulder body (link 1) | frame 1 | 228.6 | 203.2 | 203.2 | **Estimated** from the front and side views |
+| Joint 1 lower body (link 1) | frame 1 | 400 (z, 0 to 400) | 150 (dia.) | 150 (dia.) | **Measured**: solid cylinder, r 75, z 0 to 400; rotates with q1 |
+| Joint 1 upper ring (link 1) | frame 1 | 100 (z, 400 to 500) | 150 (dia.) | 150 (dia.) | **Measured**: ring, r 60 to 75, z 400 to 500; rotates with q1; bore filled for collision |

Joint 2:
| Component | Frame | Length along link (mm) | Width (mm) | Depth (mm) | Status |
 |---|---|---|---|---|---|
-| Upper arm (link 2) | frame 2 | 431.8 | 101.6 (tapers to 76.2) | 88.9 | Length **drawing**; cross-section **estimated** |
+| Link 2 part 1 | frame 2 | 100 (z, 0 to 100) | 120 (dia.) | 120 (dia.) | **Measured**: solid cylinder, x²+y² ≤ 60², origin at link 2 frame; rotates with q2 |
+| Link 2 part 2 | frame 2 | 100 (z, 100 to 200) | 150 (dia.) | 150 (dia.) | **Measured**: solid cylinder, x²+y² ≤ 75², origin at link 2 frame; rotates with q2 |
+| Link 2 part 3 | frame 2 | 400 (y, -100 to 300) | 150 (dia.) | 150 (dia.) | **Measured**: solid cylinder, (x-200)²+z² ≤ 75², axis along y; rotates with q2 |

Joint 3:
 | Component | Frame | Length along link (mm) | Width (mm) | Depth (mm) | Status |
 |---|---|---|---|---|---|
+| Link 3 plate | frame 3 | 725 (profile span, derived) | 300 (max, circle 1 dia.) | 100 (thickness) | **Measured**: plate in the xz plane, thickness 100; circle 1 r 150 with concentric hole 75 (**unit to confirm**); circle 2 r 75 with concentric hole 50 (**unit to confirm**); centers 500 apart; outer boundary is the convex hull of the two circles via the two outer tangents; rotates with q3 (**axis to confirm**) |

Joint 4:
 | Component | Frame | Length along link (mm) | Width (mm) | Depth (mm) | Status |
 |---|---|---|---|---|---|
-| Link 4 plate | frame 4 | 221 (x, -21 to 200, derived) | 100 (y, -50 to 50, derived) | 40 (z, thickness) | **Measured**: right trapezoid, parallel sides 100 (at x 0) and 40 (at x 200), 200 apart; arc R 70 bulges outward on the 100 mm side, chord 100, arc center at x 49 (derived); hole r 25 centered at (20, -10) through the thickness; hole r 10 at the diagonal intersection (142.9, 0) (**reading to confirm**); rotates with q4 |
+| Link 4 plate | frame 4 | 221 (x, -21 to 200, derived) | 100 (y, -50 to 50, derived) | 40 (z, 0 to 40) | **Measured**: right trapezoid in xy, parallel sides 100 (at x 0) and 40 (at x 200), 200 apart; arc R 70 bulges outward on the 100 mm side, chord 100, arc center at x 49 (derived); through hole r 25, axis along z, centered at (20, -10); blind hole r 10, axis along x, entering the x = 200 end face at its midpoint (y 0, z 20), depth 40 (x 160 to 200); rotates with q4 (**axis to confirm**) |



The 2.20 in tool offset is a known difference. It affects where the tool tip is, not
the joint solutions. Adding it would change the kinematics, so it stays out until we
decide to model a tool.

## Link and joint envelopes (for OBB collision)

Each envelope is a box in the link's own DH frame. Half-extents are half of the full
size along the frame axes: x along the link, y and z across it.

| Component | Frame | Length along link (in) | Width (in) | Depth (in) | Status |
|---|---|---|---|---|---|
| Base plate | world | 17.0 (x) | 16.0 (y) | 1.5 (z) | Drawing for footprint, height **estimated** |
| Pedestal column | world | 26.45 (z, to shoulder) | 5.9 | 5.9 | Column width **estimated**; 5.9 is ambiguous (see below) |
| Shoulder body (link 1) | frame 1 | 9.0 | 8.0 | 8.0 | **Estimated** from the front and side views |
| Upper arm (link 2) | frame 2 | 17.00 | 4.0 (tapers to 3.0) | 3.5 | Length **drawing**; cross-section **estimated** |
| Link 3 plate | frame 3 | 725 (x, -150 to 575, derived) | 300 (max, circle 1 dia.) | 100 (y, 200 to 300) | **Measured**: plate in the xz plane of frame 3; circle 1 r 150 with concentric hole r 75 at the origin; circle 2 r 75 with concentric hole r 50 at x 500 (confirmed +x); outline is the convex hull of the two circles; rotates with q2 about the frame y axis |
| Forearm (link 4) | frame 4 | 17.05 | 3.0 (tapers to 2.2) | 3.0 | Length **drawing**; cross-section **estimated** |
| Wrist housing (links 5, 6) | frame 5 | 9.2 | 5.5 | 5.5 | 9.2 and 5.5 **drawing** (side view); length axis **estimated** |
| Tool flange | frame 6 | 2.2 | 3.2 (diameter) | 3.2 | Diameter and height **drawing**; modeled as a box |
| Controller cabinet | world | 10.9 (height) | 8.0 | 8.0 | Height **drawing**; footprint **estimated** |

## Open points

1. **The 5.9 in dimension is ambiguous.** On the front view it spans the gap between the
   two column walls, which suggests a column width. The toolbox elbow offset (d3) is
   also 5.9 in. I have treated 5.9 as d3, since the kinematics depend on that value. The
   column width is an estimate and is marked that way.
2. **Forearm length.** The drawing says 17.05 in, the toolbox 17.00 in. The toolbox value
   is kept for the kinematics, so the envelope and the kinematics agree.
3. **Estimated values** affect only the collision envelopes. They do not change forward
   or inverse kinematics, so the Quest 1 and Quest 2 tests still hold.

## Plan for the OBB model

- One OBB per link, in its DH frame, with the half-extents above.
- Each joint gets a short box or cylinder envelope, sized from the wrist housing estimate.
- Obstacles stay as compound objects: a list of convex pieces, colliding if any piece hits.
