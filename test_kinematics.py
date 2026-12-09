"""
Round-trip tests for delta_kinematics.

Run with:  python3 test_kinematics.py      (or: python3 -m pytest)
"""

import numpy as np

from delta_kinematics import DeltaParams, UnreachableError, elbow_positions, fk, ik

P = DeltaParams()
TOL = 1e-9  # metres / radians


def test_home_is_on_axis():
    pos = fk(np.zeros(3), P)
    assert abs(pos[0]) < TOL and abs(pos[1]) < TOL and pos[2] < 0


def test_symmetric_angles_give_point_on_axis():
    for t in np.radians([-20, 0, 30, 60]):
        pos = fk(np.full(3, t), P)
        assert np.hypot(pos[0], pos[1]) < 1e-9


def test_fk_then_ik_round_trip():
    rng = np.random.default_rng(0)
    n = 0
    for _ in range(2000):
        theta = rng.uniform(P.theta_min, P.theta_max, 3)
        try:
            pos = fk(theta, P)
        except UnreachableError:
            continue
        back = ik(pos, P, check_limits=False)
        assert np.allclose(back, theta, atol=1e-7), (np.degrees(theta), np.degrees(back))
        n += 1
    assert n > 1000  # most samples must be valid


def test_ik_then_fk_round_trip():
    z0 = fk(np.radians([30, 30, 30]), P)[2]
    for x in np.linspace(-0.06, 0.06, 7):
        for y in np.linspace(-0.06, 0.06, 7):
            target = np.array([x, y, z0])
            pos = fk(ik(target, P), P)
            assert np.allclose(pos, target, atol=1e-9)


def test_lower_arm_lengths_are_respected():
    theta = np.radians([10, 35, 50])
    pos = fk(theta, P)
    elbows = elbow_positions(theta, P)
    for k, ph in enumerate(P.phi):
        wrist = pos + np.array([P.r * np.cos(ph), P.r * np.sin(ph), 0.0])
        assert abs(np.linalg.norm(wrist - elbows[k]) - P.l) < 1e-9


def test_unreachable_point_raises():
    try:
        ik(np.array([0.0, 0.0, -1.0]), P)  # far below the robot
    except UnreachableError:
        return
    raise AssertionError("expected UnreachableError")


def test_swing_limit_rejects_far_sideways_point():
    p = DeltaParams(swing_max=np.radians(10))
    z0 = fk(np.radians([30, 30, 30]), p)[2]
    try:
        ik(np.array([0.0, 0.12, z0]), p)
    except UnreachableError:
        return
    raise AssertionError("expected UnreachableError from swing limit")


def test_other_dimensions():
    p = DeltaParams(R=0.08, r=0.03, L=0.12, l=0.25)
    pos = fk(np.radians([20, 40, 25]), p)
    assert np.allclose(fk(ik(pos, p, check_limits=False), p), pos, atol=1e-9)


if __name__ == "__main__":
    tests = [v for k, v in dict(globals()).items() if k.startswith("test_")]
    for t in tests:
        t()
        print(f"PASS  {t.__name__}")
    print(f"\n{len(tests)} tests passed")
