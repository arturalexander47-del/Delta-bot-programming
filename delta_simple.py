"""
DeltaBot kinematics, simplest version.

No algebra: both functions just solve the one rule of the robot,
"every rod is exactly l long", and let SciPy find the numbers.

  ik(x, y, z)     plate position (mm)  -> 3 servo angles (deg)
  fk(t1, t2, t3)  3 servo angles (deg) -> plate position [x, y, z] (mm)

Install once:  pip install numpy scipy
"""

import numpy as np
from scipy.optimize import fsolve

R = 110.0  # base centre -> servo shaft
r = 35.0   # plate centre -> rod joint
L = 150.0  # upper arm
l = 300.0  # rod

ARMS = np.radians([0, 120, 240])  # arm directions


def rod_errors(angles, pos):
    """For each arm: (distance from elbow B to plate joint C) - l. All zero = valid pose."""
    errors = []
    for phi, t in zip(ARMS, np.radians(angles)):
        B = np.array([(R + L * np.cos(t)) * np.cos(phi), (R + L * np.cos(t)) * np.sin(phi), -L * np.sin(t)])
        C = np.array(pos) + r * np.array([np.cos(phi), np.sin(phi), 0])
        errors.append(np.linalg.norm(B - C) - l)
    return errors


def ik(x, y, z):
    # unknown = angles. Start guessing at 30 deg (elbow out).
    angles, info, ok, msg = fsolve(lambda a: rod_errors(a, (x, y, z)), [30, 30, 30], full_output=True)
    if ok != 1:
        raise ValueError("point out of reach")
    return angles


def fk(t1, t2, t3):
    # unknown = position. Start guessing below the base (robot hangs down).
    pos, info, ok, msg = fsolve(lambda p: rod_errors((t1, t2, t3), p), [0, 0, -300], full_output=True)
    if ok != 1:
        raise ValueError("these angles are impossible: rods can't reach")
    return pos


if __name__ == "__main__":
    angles_in = (45, 45, 45)
    print("end effector position at", angles_in, "deg:", fk(*angles_in).round(1), "mm")

    target = (40.0, -25.0, -300.0)
    angles = ik(*target)
    print("when end effector target position is at", target, "mm -> angles are", angles.round(2), "deg")

    print("check, FK of those angles gives:", fk(*angles).round(4), "mm")
