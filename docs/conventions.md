# PUMA 560 Reference Parameters

Source: roboticstoolbox-python 1.4.4, `roboticstoolbox/models/DH/Puma560.py`
Convention: **standard (Denavit-Hartenberg) DH**, from `RevoluteDH(...)` and the class docstring

Transform per link (standard DH): RotZ(theta) · TransZ(d) · TransX(a) · RotX(alpha)

| Link | a (m) | alpha (rad) | d (m) | theta offset (rad) | qlim (rad) |
|------|---------|-------------|---------|--------------------|-------------------|
| 1    | 0       | 1.5708      | 0.67183 | 0                  | ±2.7925 (±160°)   |
| 2    | 0.4318  | 0           | 0       | 0                  | ±1.9199 (±110°)   |
| 3    | 0.0203  | -1.5708     | 0.15005 | 0                  | ±2.3562 (±135°)   |
| 4    | 0       | 1.5708      | 0.4318  | 0                  | ±4.6426 (±266°)   |
| 5    | 0       | -1.5708     | 0       | 0                  | ±1.7453 (±100°)   |
| 6    | 0       | 0           | 0       | 0                  | ±4.6426 (±266°)   |

Notes:
- d1 = 26.45 in × 0.0254 = 0.67183 m. The toolbox includes the pedestal height, which the docstring says is 26 inches higher than the MATLAB version.
- The offset is not set in the file, so it defaults to 0 for every link.
- Joint angles are in radians. The qlim values come from the degree values in the file (for example, 160 × π/180).