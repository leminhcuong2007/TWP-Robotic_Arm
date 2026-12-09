import pathlib
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.image as mpimg
import matplotlib.pyplot as plt

OUT = pathlib.Path(__file__).resolve().parent / "fig14a.png"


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
ax.plot_surface(Xc, Yc, Zc, color="#6fa8dc", alpha=0.26, linewidth=0, antialiased=True, shade=True)

# Core line segment S_k(q)
ax.plot([a_k[0], b_k[0]], [a_k[1], b_k[1]], [a_k[2], b_k[2]], color="black", lw=2.4, zorder=10)
ax.scatter(*a_k, color="black", s=36, zorder=11)
ax.scatter(*b_k, color="black", s=36, zorder=11)

# Separated 3D sphere obstacle O_j
u_star = a_k + 0.48 * length * e3
n_hat = e2
d_clear = 0.55
R_sph = 0.52

u_cap = u_star + r_k * n_hat
v_star = u_star + (r_k + d_clear) * n_hat
c_sph = u_star + (r_k + d_clear + R_sph) * n_hat

Xs, Ys, Zs = sphere_mesh(c_sph, R_sph)
ax.plot_surface(Xs, Ys, Zs, color="#cc4125", alpha=0.78, linewidth=0, antialiased=True, shade=True)

# Closest points u*, v* and positive clearance segment
ax.plot([u_star[0], u_cap[0]], [u_star[1], u_cap[1]], [u_star[2], u_cap[2]], ":", color="#333333", lw=1.3)
ax.plot([u_cap[0], v_star[0]], [u_cap[1], v_star[1]], [u_cap[2], v_star[2]], "-", color="#0b5394", lw=2.0)
ax.scatter(*u_star, color="#222222", s=24, zorder=12)
ax.scatter(*v_star, color="#222222", s=24, zorder=12)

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