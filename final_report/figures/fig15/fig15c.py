import pathlib
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

OUT = pathlib.Path(__file__).resolve().parent / "fig15c.png"
OUT.parent.mkdir(exist_ok=True)

BOUNDS = (0.0, 10.0, 0.0, 6.5)
OBSTACLES = [
    (2.6, 2.1, 1.4, 3.6),
    (5.8, 0.8, 1.4, 3.6),
]
Q_START = np.array([1.1, 4.8])
Q_GOAL = np.array([8.9, 1.7])


def point_in_obs(p, margin=0.0):
    x, y = p
    if not (BOUNDS[0] + margin <= x <= BOUNDS[1] - margin and BOUNDS[2] + margin <= y <= BOUNDS[3] - margin):
        return True
    for ox, oy, ow, oh in OBSTACLES:
        if (ox - margin <= x <= ox + ow + margin) and (oy - margin <= y <= oy + oh + margin):
            return True
    return False


def segment_free(p1, p2, step=0.03, margin=0.08):
    dist = np.linalg.norm(p2 - p1)
    n = max(2, int(np.ceil(dist / step)) + 1)
    for a in np.linspace(0.0, 1.0, n):
        if point_in_obs((1.0 - a) * p1 + a * p2, margin=margin):
            return False
    return True


def steer(p_from, p_to, eps):
    vec = p_to - p_from
    d = np.linalg.norm(vec)
    return p_to.copy() if d <= eps else p_from + (eps / d) * vec


def extend_greedy(nodes, parents, target, eps, max_steps=25):
    dists = np.linalg.norm(np.array(nodes) - target, axis=1)
    idx = int(np.argmin(dists))
    curr = nodes[idx]
    for _ in range(max_steps):
        nxt = steer(curr, target, eps)
        if np.linalg.norm(nxt - curr) < 1e-9 or not segment_free(curr, nxt):
            break
        nodes.append(nxt)
        parents.append(idx)
        idx = len(nodes) - 1
        curr = nxt
        if np.linalg.norm(curr - target) < 1e-6:
            return idx, True
    return idx, False


def extract_path(nodes, parents, idx):
    path = []
    while idx != -1:
        path.append(nodes[idx])
        idx = parents[idx]
    return np.array(path[::-1])


def plan_bidirectional_rrt_connect(seed=14, min_nodes_each=375, eps=0.24):
    rng = np.random.default_rng(seed)
    nodes_a, parents_a = [Q_START.copy()], [-1]
    nodes_b, parents_b = [Q_GOAL.copy()], [-1]
    for it in range(3000):
        q_rand = np.array([
            rng.uniform(0.15, 9.85),
            rng.uniform(0.15, 6.35),
        ])
        ready = (len(nodes_a) >= min_nodes_each) and (len(nodes_b) >= min_nodes_each)
        connect_steps = 45 if ready else 2
        if it % 2 == 0:
            idx_a, _ = extend_greedy(nodes_a, parents_a, q_rand, eps, max_steps=2)
            idx_b, reached = extend_greedy(nodes_b, parents_b, nodes_a[idx_a], eps, max_steps=connect_steps)
        else:
            idx_b, _ = extend_greedy(nodes_b, parents_b, q_rand, eps, max_steps=2)
            idx_a, reached = extend_greedy(nodes_a, parents_a, nodes_b[idx_b], eps, max_steps=connect_steps)
        if reached and ready:
            pa = extract_path(nodes_a, parents_a, idx_a)
            pb = extract_path(nodes_b, parents_b, idx_b)[::-1]
            return np.vstack([pa, pb[1:]])
    raise RuntimeError("Failed to connect trees")


def shortcut_path(path, seed=120, n_iter=300):
    rng = np.random.default_rng(seed)
    pts = [p.copy() for p in path]
    for _ in range(n_iter):
        if len(pts) <= 2:
            break
        i = int(rng.integers(0, len(pts) - 2))
        j = int(rng.integers(i + 2, len(pts)))
        if segment_free(pts[i], pts[j], step=0.02, margin=0.10):
            pts = pts[: i + 1] + pts[j:]
    return np.array(pts)


raw_path = plan_bidirectional_rrt_connect(seed=14, min_nodes_each=375, eps=0.24)
smooth_path = shortcut_path(raw_path, seed=120, n_iter=300)

fig, ax = plt.subplots(figsize=(6.2, 4.1))

# Same two rectangular obstacles (no trees, no C_free / C_obs labels)
for ox, oy, ow, oh in OBSTACLES:
    ax.add_patch(Rectangle((ox, oy), ow, oh, facecolor="#b8bec6", edgecolor="black", lw=1.1, zorder=2))

# Identical jagged red path from fig15b.py + black shortcut-smoothed path
ax.plot(raw_path[:, 0], raw_path[:, 1], color="#d62728", lw=2.0, alpha=0.85,
        label="raw path (RRT-Connect)", zorder=3)
ax.plot(smooth_path[:, 0], smooth_path[:, 1], color="black", lw=2.3,
        label="shortcutted path", zorder=4)

# Start and goal markers + labels
ax.scatter(*Q_START, s=55, color="#1f77b4", edgecolor="black", linewidth=0.9, zorder=5)
ax.scatter(*Q_GOAL, s=55, color="#e6b800", edgecolor="black", linewidth=0.9, zorder=5)
ax.text(Q_START[0], Q_START[1] + 0.30, r"$q_{\mathrm{start}}$",
        fontsize=9.5, ha="center", va="bottom", zorder=6)
ax.text(Q_GOAL[0], Q_GOAL[1] - 0.32, r"$q_{\mathrm{goal}}$",
        fontsize=9.5, ha="center", va="top", zorder=6)

ax.legend(fontsize=8.5, loc="upper right", framealpha=0.92)

# Surrounding bounding rectangle only (no ticks or axis labels)
ax.set_xlim(BOUNDS[0], BOUNDS[1])
ax.set_ylim(BOUNDS[2], BOUNDS[3])
ax.set_aspect("equal")
ax.set_xticks([])
ax.set_yticks([])
for spine in ax.spines.values():
    spine.set_visible(True)
    spine.set_linewidth(1.2)
    spine.set_color("black")

fig.tight_layout(pad=0.3)
fig.savefig(OUT, dpi=300)
print("wrote", OUT)