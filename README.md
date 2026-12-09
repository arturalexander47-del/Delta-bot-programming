# DeltaBot code (starter)

Python kinematics, simulation and servo tools for the 3-DOF Delta robot (MX-64AT servos, U2D2).

**Start here:** `delta_draft.py` (short IK/FK draft) and `plan/code-plan.md` (flowchart + timeline). The other files are fuller versions to grow into later.

## Setup

```
pip install -r requirements.txt
```

## Files

| File | What it does |
|---|---|
| `delta_kinematics.py` | Inverse (IK) and forward (FK) kinematics. All dimensions are in `DeltaParams` (R, r, L, l, joint limits, rod swing limit), so they can change with the CAD. |
| `test_kinematics.py` | 8 tests: FK→IK and IK→FK round trips over thousands of poses, rod lengths, limits. `python3 test_kinematics.py` |
| `workspace.py` | Samples the joint space and plots the reachable workspace, plus the largest circle that fits at each height. Writes `plots/workspace.png`. |
| `circle_sim.py` | Runs a 60 mm circle through IK at 100 Hz, checks it with FK, plots joint angles and speeds against the MX-64 limit. Writes `plots/circle_sim.png` and `plots/circle_joint_angles.csv`. Options: `--radius --period --z --dt`. |
| `dxl_servo.py` | Dynamixel SDK tool for the U2D2: `scan`, `read`, `move --deg a b c`, `off`. Supports Protocol 1.0 and 2.0. Converts Delta joint angles to servo ticks. |

## Conventions

- Base frame at the centre of the base plate, z up, so the effector works at negative z.
- Arms at 0°, 120°, 240° around z. Joint angle θ is 0 with the upper arm horizontal and positive downward.
- Metres and radians in code; plots show mm and degrees.

## Placeholder dimensions (to replace from Onshape)

R = 100 mm base radius, r = 35 mm effector radius, L = 150 mm upper arm, l = 300 mm CF rods, joints −40° to 90°, rod swing ≤ 35°.

With these numbers: the workspace runs from about z = −145 to −445 mm, with a full 340 mm diameter circle reachable between roughly z = −205 and −330 mm (rod swing is the limit there). A 60 mm circle in 2 s needs only ~13 rpm peak, about 20 % of the MX-64 no-load speed.

## Before first power-up with the U2D2

1. Give the servos unique IDs 1, 2, 3 in DYNAMIXEL Wizard 2.0 (factory ID is 1 on all of them).
2. Decide on Protocol 2.0 (firmware update in Wizard) or keep 1.0. 2.0 is needed for current-based (force) control later.
3. With the arms off the rods, set each upper arm horizontal and run `read`. Put those tick values into `ZERO_OFFSET_TICKS` and check `DIRECTION`.
4. Only then `move` with small angles.

## Not modelled yet

Dynamics and torque, gravity load, the Jacobian, rod-end swing in the second axis, and calibration errors.
