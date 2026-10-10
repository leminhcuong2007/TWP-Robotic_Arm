"""Play a joint trajectory in the viewer."""
import time

import numpy as np


def play(viewer, qs, fps=30.0):
    """Draw each joint vector in order at `fps` frames per second."""
    dt = 1.0 / fps
    for q in np.asarray(qs):
        t0 = time.perf_counter()
        viewer.set_q(q)
        time.sleep(max(0.0, dt - (time.perf_counter() - t0)))
