# DeltaBot code plan (proposed)

## How the software fits together

![flowchart](code_flowchart.png)

Python first, and simulation first. Everything left of the hardware (yellow) can be built and tested now. The yellow boxes come in once the U2D2 arrives.

## Timeline, Oct 2026 to May 2027

![timeline](code_timeline.png)

| Month | Software goal |
|---|---|
| Oct | Python IK/FK draft, check it with a simple workspace plot |
| Nov | U2D2 + Dynamixel SDK: ping, read and move each servo; set IDs and zero offsets |
| Dec | Move the end-effector to chosen points (position control). Lighter around exams |
| Jan | Smooth trajectories: line, circle, pick-and-place |
| Feb | Accuracy tests: commanded vs measured position |
| Mar | Current / force control on the MX-64 (Protocol 2.0) |
| Apr–May | Stretch goal (simple haptics demo or C++ port), results and report |

## Starting point

`delta_draft.py`: about 60 lines with `ik(x, y, z)` and `fk(t1, t2, t3)`. Run `python3 delta_draft.py`.
