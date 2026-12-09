"""
Inverse and forward kinematics for a 3-DOF rotary Delta robot (Clavel type).

Conventions
-----------
- Base frame origin at the centre of the base plate, z axis pointing UP.
  The end-effector works below the base, so its z is negative.
- Arm i (i = 0, 1, 2) sits at angle phi_i = 0, 120, 240 deg around z.
- Joint angle theta_i is measured from the horizontal plane, positive DOWNWARD.
  theta = 0 means the upper arm is horizontal, pointing outward.
- All lengths in metres, angles in radians.

Geometry (DeltaParams)
----------------------
  R : base radius        centre of base -> servo shaft axis
  r : effector radius    centre of effector -> lower-arm joint
  L : upper arm length   servo shaft -> elbow joint (the driven arm)
  l : lower arm length   elbow joint -> effector joint (the carbon-fibre rods)

Every dimension is a parameter, so the same code works when the CAD changes.
"""

from dataclasses import dataclass, field

import numpy as np

PHI = np.radians([0.0, 120.0, 240.0])


@dataclass
class DeltaParams:
    R: float = 0.100  # base radius [m]
    r: float = 0.035  # effector radius [m]
    L: float = 0.150  # upper (driven) arm [m]
    l: float = 0.300  # lower arm, CF rods [m]
    theta_min: float = np.radians(-40.0)  # joint limits [rad]
    theta_max: float = np.radians(90.0)
    # Max sideways swing of the lower rods out of the upper arm's plane. This is
    # what the rod-end / ball joints physically allow; check the part datasheet.
    swing_max: float = np.radians(35.0)
    phi: np.ndarray = field(default_factory=lambda: PHI.copy())


class UnreachableError(ValueError):
    """Target point is outside the reachable workspace."""


def _rotz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def elbow_positions(theta, p: DeltaParams):
    """Elbow joint positions (3x3, one row per arm) in the base frame."""
    rows = []
    for th, ph in zip(theta, p.phi):
        local = np.array([p.R + p.L * np.cos(th), 0.0, -p.L * np.sin(th)])
        rows.append(_rotz(ph) @ local)
    return np.array(rows)


def _ik_single(x, y, z, phi, p: DeltaParams):
    """Joint angle for one arm. Returns theta or raises UnreachableError."""
    # Rotate the target into this arm's local frame (arm lies along +x).
    xl = x * np.cos(phi) + y * np.sin(phi)
    yl = -x * np.sin(phi) + y * np.cos(phi)
    # Distance constraint |wrist - elbow| = l gives E cos(th) + F sin(th) = G.
    a = xl + p.r - p.R
    E = -2.0 * a * p.L
    F = 2.0 * z * p.L
    G = p.l**2 - a**2 - yl**2 - z**2 - p.L**2
    n = np.hypot(E, F)
    if n < 1e-12 or abs(G) > n:
        raise UnreachableError(f"arm at {np.degrees(phi):.0f} deg cannot reach ({x:.3f}, {y:.3f}, {z:.3f})")
    base = np.arctan2(F, E)
    delta = np.arccos(np.clip(G / n, -1.0, 1.0))
    candidates = [base + delta, base - delta]
    # Wrap to (-pi, pi] and keep the "elbow out" branch (largest cos theta).
    candidates = [np.arctan2(np.sin(c), np.cos(c)) for c in candidates]
    swing = np.arcsin(min(abs(yl) / p.l, 1.0))
    return max(candidates, key=np.cos), swing


def ik(pos, p: DeltaParams = None, check_limits=True):
    """Inverse kinematics: effector position (x, y, z) -> joint angles (3,).

    With check_limits, also rejects points that break the joint limits or the
    rod-end swing limit, so only physically reachable points get through.
    """
    p = p or DeltaParams()
    x, y, z = pos
    sol = [_ik_single(x, y, z, ph, p) for ph in p.phi]
    theta = np.array([s[0] for s in sol])
    if check_limits:
        if np.any(theta < p.theta_min) or np.any(theta > p.theta_max):
            raise UnreachableError(f"joint limits exceeded: {np.degrees(theta).round(1)} deg")
        swing = max(s[1] for s in sol)
        if swing > p.swing_max:
            raise UnreachableError(f"rod swing {np.degrees(swing):.1f} deg exceeds limit")
    return theta


def fk(theta, p: DeltaParams = None):
    """Forward kinematics: joint angles (3,) -> effector position (3,).

    The effector centre lies a distance l from each elbow shifted inward by r,
    so FK is the intersection of three spheres (trilateration). Of the two
    intersections, the lower one (more negative z) is the physical one.
    """
    p = p or DeltaParams()
    c = []
    for th, ph in zip(theta, p.phi):
        local = np.array([p.R - p.r + p.L * np.cos(th), 0.0, -p.L * np.sin(th)])
        c.append(_rotz(ph) @ local)
    c1, c2, c3 = c

    d = np.linalg.norm(c2 - c1)
    if d < 1e-12:
        raise UnreachableError("degenerate configuration")
    ex = (c2 - c1) / d
    i = ex @ (c3 - c1)
    ey_raw = c3 - c1 - i * ex
    j = np.linalg.norm(ey_raw)
    if j < 1e-12:
        raise UnreachableError("degenerate configuration")
    ey = ey_raw / j
    ez = np.cross(ex, ey)

    # Equal sphere radii (all l) simplify the standard trilateration formulae.
    xs = d / 2.0
    ys = (i**2 + j**2) / (2.0 * j) - (i / j) * xs
    zs2 = p.l**2 - xs**2 - ys**2
    if zs2 < 0:
        raise UnreachableError("spheres do not intersect for these joint angles")
    zs = np.sqrt(zs2)

    s1 = c1 + xs * ex + ys * ey + zs * ez
    s2 = c1 + xs * ex + ys * ey - zs * ez
    return s1 if s1[2] < s2[2] else s2


def home_position(p: DeltaParams = None):
    """Effector position with all three arms horizontal (theta = 0)."""
    return fk(np.zeros(3), p)
