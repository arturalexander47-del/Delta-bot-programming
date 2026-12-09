"""
Reachable workspace of the Delta robot.

Samples the joint space inside the joint limits, runs FK on every sample and
plots the reachable points. Also reports the largest circle centred on the
z axis that fits at a few heights, which tells us how big a task area we get
for the current arm lengths.

Run:  python3 workspace.py            -> plots/workspace.png
"""

import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from delta_kinematics import DeltaParams, UnreachableError, fk, ik

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "plots")


def sample_workspace(p: DeltaParams, n=30):
    """FK over a joint grid, keeping points that also pass the rod swing limit."""
    t = np.linspace(p.theta_min, p.theta_max, n)
    pts = []
    for a in t:
        for b in t:
            for c in t:
                try:
                    pos = fk((a, b, c), p)
                    ik(pos, p)  # applies the swing limit
                    pts.append(pos)
                except UnreachableError:
                    pass
    return np.array(pts)


def max_circle_radius(z, p: DeltaParams, r_max=0.3, n_angles=36):
    """Largest radius (on a 2 mm grid) where a full circle at height z is reachable."""
    best = 0.0
    for rad in np.arange(0.0, r_max, 0.002):
        try:
            for a in np.linspace(0, 2 * np.pi, n_angles, endpoint=False):
                ik((rad * np.cos(a), rad * np.sin(a), z), p)
        except UnreachableError:
            break
        best = rad
    return best


def main():
    p = DeltaParams()
    pts = sample_workspace(p)
    os.makedirs(OUT, exist_ok=True)

    fig = plt.figure(figsize=(13, 4.6))
    ax = fig.add_subplot(1, 3, 1, projection="3d")
    ax.scatter(pts[:, 0] * 1e3, pts[:, 1] * 1e3, pts[:, 2] * 1e3, s=0.5, c=pts[:, 2], cmap="viridis", alpha=0.4)
    ax.set_xlabel("x [mm]"); ax.set_ylabel("y [mm]"); ax.set_zlabel("z [mm]")
    ax.set_title("Reachable points (FK of joint grid)")

    ax2 = fig.add_subplot(1, 3, 2)
    band = np.abs(pts[:, 1]) < 0.006
    ax2.scatter(pts[band, 0] * 1e3, pts[band, 2] * 1e3, s=1, c="tab:blue")
    ax2.set_xlabel("x [mm]"); ax2.set_ylabel("z [mm]"); ax2.set_aspect("equal")
    ax2.set_title("Side slice (|y| < 6 mm)")
    ax2.grid(alpha=0.3)

    ax3 = fig.add_subplot(1, 3, 3)
    zs = np.linspace(pts[:, 2].max(), pts[:, 2].min(), 25)
    radii = [max_circle_radius(z, p) for z in zs]
    ax3.plot(np.array(radii) * 1e3, zs * 1e3, "o-", ms=3)
    ax3.set_xlabel("largest full circle radius [mm]"); ax3.set_ylabel("z [mm]")
    ax3.set_title("Usable task area vs height")
    ax3.grid(alpha=0.3)

    fig.suptitle(
        f"Delta workspace  R={p.R*1e3:.0f}  r={p.r*1e3:.0f}  L={p.L*1e3:.0f}  l={p.l*1e3:.0f} mm, "
        f"joints {np.degrees(p.theta_min):.0f}..{np.degrees(p.theta_max):.0f} deg, rod swing <= {np.degrees(p.swing_max):.0f} deg"
    )
    fig.tight_layout()
    path = os.path.join(OUT, "workspace.png")
    fig.savefig(path, dpi=140)

    k = int(np.argmax(radii))
    print(f"{len(pts)} reachable samples")
    print(f"x range {pts[:,0].min()*1e3:.0f}..{pts[:,0].max()*1e3:.0f} mm, "
          f"z range {pts[:,2].min()*1e3:.0f}..{pts[:,2].max()*1e3:.0f} mm")
    print(f"best height z = {zs[k]*1e3:.0f} mm, full circle radius {radii[k]*1e3:.0f} mm")
    print(f"saved {path}")


if __name__ == "__main__":
    main()
