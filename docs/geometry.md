# PUMA 560 geometry for collision modeling

Units: meters in code. Drawing values are in inches (1 in = 0.0254 m).

Sources:
- **Drawing**: dimensioned Unimate PUMA 560 drawing (inches), as used on the vlabs page.
- **Toolbox**: kinematic parameters in `roboticstoolbox/models/DH/Puma560.py` (1.4.4).
- **Estimated**: my judgement from the drawing's proportions. These are not measured
  and must be replaced if real dimensions become available.

## Kinematic dimensions (already in `dh.hpp`)

| Quantity | Drawing (in) | Meters used | Source | Note |
|---|---|---|---|---|
| Pedestal, base to shoulder axis (d1) | 26.45 | 0.67183 | Drawing, Toolbox | Matches exactly |
| Upper arm length (a2) | 17.00 | 0.4318 | Drawing, Toolbox | Matches exactly |
| Forearm length (d4) | 17.05 | 0.4318 | Drawing (17.05), Toolbox (17.00) | Toolbox value used; 1.3 mm difference |
| Elbow offset (d3) | 5.9 | 0.15005 | Toolbox (5.908 in) | Drawing rounds to 5.9 |
| Wrist offset (a3) | not labeled | 0.0203 | Toolbox (0.80 in) | Not on the drawing |
| Wrist center to tool flange | 2.20 | 0 in model | Drawing | **Not in kinematics**: DH places the tool at the wrist center (d6 = 0), as in the toolbox |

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
| Elbow housing (link 3) | frame 3 | 5.9 | 4.0 | 4.0 | Length **toolbox**; cross-section **estimated** |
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
