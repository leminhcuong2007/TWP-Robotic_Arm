import pathlib
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.image as mpimg
import matplotlib.pyplot as plt

OUT = pathlib.Path(__file__).resolve().parent / "fig14b.png"


def capsule_mesh(a, b, r, n_theta=64, n_cap=20, n_cyl=24):
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    vec = b - a
    length = np.linalg.norm(vec)
    e3 = vec / length

    ref = np.array([0.0, 0.0, 1.0]) if abs(e3[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    e1 = np.cross(ref, e3)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(e3, e1)

    alpha_bot = np.linspace(-0.5 * np.pi, 0.0, n_cap)
    z_bot = r * np.sin(alpha_bot)
    rho_bot = r * np.cos(alpha_bot)

    z_mid = np.linspace(0.0, length, n_cyl)[1:-1]
    rho_mid = np.full_like(z_mid, r)

    alpha_top = np.linspace(0.0, 0.5 * np.pi, n_cap)
    z_top = length + r * np.sin(alpha_top)
    rho_top = r * np.cos(alpha_top)

    z_ax = np.concatenate([z_bot, z_mid, z_top])
    rho = np.concatenate([rho_bot, rho_mid, rho_top])
    theta = np.linspace(0.0, 2.0 * np.pi, n_theta)

    Z_AX, TH = np.meshgrid(z_ax, theta, indexing="ij")
    RHO, _ = np.meshgrid(rho, theta, indexing="ij")

    pts = (
        a[None, None, :]
        + Z_AX[:, :, None] * e3[None, None, :]
        + RHO[:, :, None] * (np.cos(TH)[:, :, None] * e1[None, None, :] + np.sin(TH)[:, :, None] * e2[None, None, :])
    )
    return pts[..., 0], pts[..., 1], pts[..., 2], e1, e2, e3, length


def sphere_mesh(center, radius, n_u=48, n_v=32):
    u = np.linspace(0.0, 2.0 * np.pi, n_u)
    v = np.linspace(0.0, np.pi, n_v)
    U, V = np.meshgrid(u, v, indexing="ij")
    x = center[0] + radius * np.cos(U) * np.sin(V)
    y = center[1] + radius * np.sin(U) * np.sin(V)
    z = center[2] + radius * np.cos(V)
    return x, y, z


fig = plt.figure(figsize=(5.4, 4.4), dpi=300)
ax = fig.add_subplot(111, projection="3d")

# 3D link endpoints and capsule radius
a_k = np.array([0.0, 0.0, 0.0])
b_k = np.array([2.6, 1.1, 0.7])
r_k = 0.42

Xc, Yc, Zc, e1, e2, e3, length = capsule_mesh(a_k, b_k, r_k)
ax.plot_surface(Xc, Yc, Zc, color="#e06666", alpha=0.25, linewidth=0, antialiased=True, shade=True)

# Core line segment S_k(q) = \overline{a_k b_k}
ax.plot([a_k[0], b_k[0]], [a_k[1], b_k[1]], [a_k[2], b_k[2]], color="black", lw=2.4, zorder=10)
ax.scatter(*a_k, color="black", s=36, zorder=11)
ax.scatter(*b_k, color="black", s=36, zorder=11)

# Penetrating 3D sphere obstacle O_j: dist_GJK(S_k, O_j) = d_gjk < r_k => d_{k,j}(q) < 0
z_star = 0.50 * length
u_star = a_k + z_star * e3
n_hat = e2
d_gjk = 0.18   # < r_k (0.42), so d_{k,j}(q) = -0.24 < 0
R_sph = 0.56
d_center = d_gjk + R_sph

v_star = u_star + d_gjk * n_hat
c_sph = u_star + d_center * n_hat

Xs, Ys, Zs = sphere_mesh(c_sph, R_sph)
ax.plot_surface(Xs, Ys, Zs, color="#cc0000", alpha=0.68, linewidth=0, antialiased=True, shade=True)

# 3D intersection curve where sphere O_j pierces cylinder of capsule L_k(q)
sin_min = (r_k**2 + d_center**2 - R_sph**2) / (2.0 * d_center * r_k)
th_min = np.arcsin(np.clip(sin_min, -1.0, 1.0))
th_max = np.pi - th_min
psi = np.linspace(0.0, 2.0 * np.pi, 160)
th_ring = 0.5 * (th_min + th_max) + 0.5 * (th_max - th_min) * np.cos(psi)
dz_sq = np.maximum(0.0, R_sph**2 - (r_k**2 + d_center**2 - 2.0 * d_center * r_k * np.sin(th_ring)))
z_ring = z_star + np.sqrt(dz_sq) * np.sin(psi)

ring_pts = (
    a_k[None, :]
    + z_ring[:, None] * e3[None, :]
    + r_k * (np.cos(th_ring)[:, None] * e1[None, :] + np.sin(th_ring)[:, None] * e2[None, :])
)
ax.plot(ring_pts[:, 0], ring_pts[:, 1], ring_pts[:, 2], color="#660000", lw=1.6, linestyle="--")

# Segment between u* on core segment and v* inside capsule
ax.plot([u_star[0], v_star[0]], [u_star[1], v_star[1]], [u_star[2], v_star[2]], color="#990000", lw=2.0)
ax.scatter(*u_star, color="black", s=24, zorder=12)
ax.scatter(*v_star, color="#660000", s=24, zorder=12)

# Tight per-axis bounds with true 1:1:1 aspect proportions and no axes
mins = np.minimum(np.minimum(a_k - r_k, b_k - r_k), c_sph - R_sph)
maxs = np.maximum(np.maximum(a_k + r_k, b_k + r_k), c_sph + R_sph)
spans = maxs - mins
ax.set_xlim(mins[0], maxs[0])
ax.set_ylim(mins[1], maxs[1])
ax.set_zlim(mins[2], maxs[2])
ax.set_box_aspect(spans)
ax.view_init(elev=22, azim=-58)
ax.set_axis_off()

# Render and crop excess white margin directly from the RGBA buffer
fig.subplots_adjust(left=0, right=1, top=1, bottom=0)
fig.canvas.draw()
rgba = np.asarray(fig.canvas.buffer_rgba())
ys, xs = np.where(np.any(rgba[..., :3] < 255, axis=-1))
pad = 15
y0, y1 = max(0, ys.min() - pad), min(rgba.shape[0], ys.max() + pad + 1)
x0, x1 = max(0, xs.min() - pad), min(rgba.shape[1], xs.max() + pad + 1)
mpimg.imsave(OUT, rgba[y0:y1, x0:x1], dpi=300)
print("wrote", OUT)