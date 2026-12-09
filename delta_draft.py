"""
DeltaBot kinematics draft. Follows plan/kinematics-derivation.md step for step.

  ik(x, y, z)     plate position (mm)  -> 3 servo angles (deg)
  fk(t1, t2, t3)  3 servo angles (deg) -> plate position [x, y, z] (mm)

Origin at the centre of the base plate, z up (plate has negative z).
Angle 0 = upper arm horizontal, positive = arm tilted down.
"""

import numpy as np

R = 110.0  # base centre -> servo shaft
r = 35.0   # plate centre -> rod joint
L = 150.0  # upper arm
l = 300.0  # rod

ARMS = np.radians([0, 120, 240])  # arm directions phi_i


def ik(x, y, z):
    angles = []

    for phi in ARMS:
        # (2) rotate so this arm lies along x
        xa = x * np.cos(phi) + y * np.sin(phi)
        ya = -x * np.sin(phi) + y * np.cos(phi)

        # (3) rod length = l  ->  E cos(t) + F sin(t) = G
        a = xa + r - R
        E = -2 * a * L
        F = 2 * z * L
        G = l**2 - a**2 - ya**2 - z**2 - L**2

        # (4) t = tan(theta/2) turns it into (G+E) t^2 - 2F t + (G-E) = 0
        disc = E**2 + F**2 - G**2
        if disc < 0:
            raise ValueError("point out of reach")
        t = (F + np.sqrt(disc)) / (G + E)  # + sign = elbow out

        # (5) back to the angle
        angles.append(np.degrees(2 * np.arctan(t)))

    return np.array(angles)


def fk(t1, t2, t3):
    # (6) elbow positions shifted in by r = sphere centres D_i
    D = []
    for phi, t in zip(ARMS, np.radians([t1, t2, t3])):
        d = R - r + L * np.cos(t)
        D.append(np.array([d * np.cos(phi), d * np.sin(phi), -L * np.sin(t)]))
    D = np.array(D)
    w = (D**2).sum(axis=1)  # w_i = X_i^2 + Y_i^2 + Z_i^2

    # (7) subtract sphere 1 from spheres 2 and 3 -> two linear equations
    #     M @ [x, y] + N * z = K
    M = 2 * (D[1:, :2] - D[0, :2])
    N = 2 * (D[1:, 2] - D[0, 2])
    K = w[1:] - w[0]

    # (8) solve for x and y in terms of z:  [x, y] = A z + B
    Minv = np.linalg.inv(M)
    A = -Minv @ N
    B = Minv @ K

    # (9) put into sphere 1 -> quadratic  qa z^2 + qb z + qc = 0
    Bs = B - D[0, :2]
    qa = A @ A + 1
    qb = 2 * (A @ Bs) - 2 * D[0, 2]
    qc = Bs @ Bs + D[0, 2]**2 - l**2
    disc = qb**2 - 4 * qa * qc
    if disc < 0:
        raise ValueError("these angles are impossible: rods can't reach")
    z = (-qb - np.sqrt(disc)) / (2 * qa)  # lower root: robot hangs down

    x, y = A * z + B
    return np.array([x, y, z])


if __name__ == "__main__":
    angles_in = (45, 45, 45)
    print("end effector position at", angles_in, "deg:", fk(*angles_in).round(1), "mm")

    target = (40.0, -25.0, -300.0)
    angles = ik(*target)
    print("when end effector target position is at", target, "mm -> angles are", angles.round(2), "deg")

    print("check, FK of those angles gives:", fk(*angles).round(4), "mm")
