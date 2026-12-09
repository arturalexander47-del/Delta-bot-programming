"""
Circle trajectory simulation.

Generates a horizontal circle for the end-effector, solves IK at every time
step (100 Hz), checks the result with FK, and works out joint speeds. Speeds
are compared with the MX-64AT no-load speed at 12 V (about 63 rpm), so we can
see how fast the real robot could follow this path.

Run:  python3 circle_sim.py            -> plots/circle_sim.png
      python3 circle_sim.py --radius 0.05 --period 2 --z -0.30
"""

import argparse
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from delta_kinematics import DeltaParams, elbow_positions, fk, ik

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "plots")
MX64_NO_LOAD = 63 * 2 * np.pi / 60  # rad/s at 12 V


def circle(radius, period, z, dt, cycles=1):
    """Circle with a smooth (cosine) speed ramp so velocity starts and ends at zero."""
    T = period * cycles
    t = np.arange(0.0, T + dt / 2, dt)
    s = 0.5 * (1 - np.cos(np.pi * t / T))  # 0 -> 1, zero speed at both ends
    ang = 2 * np.pi * cycles * s
    pos = np.stack([radius * np.cos(ang), radius * np.sin(ang), np.full_like(t, z)], axis=1)
    return t, pos


def draw_robot(ax, theta, p, colour="k"):
    elbows = elbow_positions(theta, p)
    e = fk(theta, p)
    for k, ph in enumerate(p.phi):
        shaft = np.array([p.R * np.cos(ph), p.R * np.sin(ph), 0.0])
        wrist = e + np.array([p.r * np.cos(ph), p.r * np.sin(ph), 0.0])
        ax.plot(*np.c_[shaft, elbows[k]] * 1e3, color="tab:red", lw=3)
        ax.plot(*np.c_[elbows[k], wrist] * 1e3, color="tab:gray", lw=1.5)
    a = np.r_[p.phi, p.phi[0]]
    ax.plot(p.R * np.cos(a) * 1e3, p.R * np.sin(a) * 1e3, 0 * a, color=colour, lw=2)
    ax.plot((e[0] + p.r * np.cos(a)) * 1e3, (e[1] + p.r * np.sin(a)) * 1e3, np.full_like(a, e[2]) * 1e3,
            color=colour, lw=2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--radius", type=float, default=0.06, help="circle radius [m]")
    ap.add_argument("--period", type=float, default=2.0, help="time for one lap [s]")
    ap.add_argument("--z", type=float, default=-0.30, help="circle height [m]")
    ap.add_argument("--dt", type=float, default=0.01, help="time step [s] (0.01 = 100 Hz)")
    args = ap.parse_args()

    p = DeltaParams()
    t, path = circle(args.radius, args.period, args.z, args.dt)
    theta = np.array([ik(x, p) for x in path])
    check = np.array([fk(th, p) for th in theta])
    err = np.linalg.norm(check - path, axis=1)
    qd = np.gradient(theta, args.dt, axis=0)

    os.makedirs(OUT, exist_ok=True)
    fig = plt.figure(figsize=(13, 8))

    ax = fig.add_subplot(2, 2, 1, projection="3d")
    draw_robot(ax, theta[0], p)
    ax.plot(*(path.T * 1e3), color="tab:blue", lw=1.5, label="target path")
    ax.set_xlabel("x [mm]"); ax.set_ylabel("y [mm]"); ax.set_zlabel("z [mm]")
    ax.set_title("Robot at start of circle"); ax.legend(loc="upper left")
    ax.set_box_aspect((1, 1, 1))

    ax = fig.add_subplot(2, 2, 2)
    for k in range(3):
        ax.plot(t, np.degrees(theta[:, k]), label=f"joint {k+1}")
    ax.set_xlabel("t [s]"); ax.set_ylabel("angle [deg]"); ax.set_title("Joint angles from IK")
    ax.legend(); ax.grid(alpha=0.3)

    ax = fig.add_subplot(2, 2, 3)
    for k in range(3):
        ax.plot(t, qd[:, k] * 60 / (2 * np.pi), label=f"joint {k+1}")
    lim = MX64_NO_LOAD * 60 / (2 * np.pi)
    ax.axhline(lim, color="r", ls="--", lw=1, label="MX-64 no-load (12 V)")
    ax.axhline(-lim, color="r", ls="--", lw=1)
    ax.set_xlabel("t [s]"); ax.set_ylabel("speed [rpm]"); ax.set_title("Joint speeds")
    ax.legend(fontsize=8); ax.grid(alpha=0.3)

    ax = fig.add_subplot(2, 2, 4)
    ax.plot(t, err * 1e9)
    ax.set_xlabel("t [s]"); ax.set_ylabel("|FK(IK(p)) - p| [nm]")
    ax.set_title(f"IK -> FK round-trip error (max {err.max()*1e9:.1e} nm, i.e. exact)")
    ax.grid(alpha=0.3)

    fig.suptitle(f"Circle r={args.radius*1e3:.0f} mm at z={args.z*1e3:.0f} mm, {args.period:.1f} s per lap")
    fig.tight_layout()
    out = os.path.join(OUT, "circle_sim.png")
    fig.savefig(out, dpi=130)

    peak = np.abs(qd).max()
    print(f"{len(t)} points at {1/args.dt:.0f} Hz")
    print(f"joint range {np.degrees(theta.min()):.1f}..{np.degrees(theta.max()):.1f} deg")
    print(f"peak joint speed {peak*60/(2*np.pi):.1f} rpm ({100*peak/MX64_NO_LOAD:.0f}% of MX-64 no-load)")
    print(f"max round-trip error {err.max()*1e3:.2e} mm")
    print(f"saved {out}")

    np.savetxt(os.path.join(OUT, "circle_joint_angles.csv"),
               np.c_[t, np.degrees(theta)], delimiter=",", fmt="%.5f",
               header="t_s,theta1_deg,theta2_deg,theta3_deg", comments="")


if __name__ == "__main__":
    main()
