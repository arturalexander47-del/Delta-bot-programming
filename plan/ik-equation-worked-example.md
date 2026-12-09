# The IK equation, explained with real numbers

Forget the formula for a moment. The whole of `ik` answers one question:

> **At what servo angle is the rod exactly 300 mm long?**

Everything else is a shortcut for answering that quickly.

## Example: arm 1, target plate position (40, −25, −300) mm

Arm 1 points along x, so no rotation is needed (xa = 40, ya = −25).

### The two ends of the rod

**Bottom end (on the plate).** It sits 35 mm (r) out from the plate centre, along the arm's direction:

```
plate joint = (40 + 35, −25, −300) = (75, −25, −300)
```

This point is fixed, because we chose where the plate goes.

**Top end (the elbow).** It moves when the servo turns. The servo shaft is 100 mm (R) out from the centre. The upper arm is 150 mm (L) long and points down at angle θ:

```
elbow = (100 + 150·cos θ,  0,  −150·sin θ)
```

This is just "go out along the arm, then tilt down", using the cos and sin of a right-angled triangle with hypotenuse 150.

### Try some angles

The distance between the two ends comes from 3D Pythagoras: √(dx² + dy² + dz²).

| Servo angle θ | Elbow position | Distance to plate joint |
|---|---|---|
| 0° | (250, 0, 0) | 348.2 mm (too long) |
| 10° | (247.7, 0, −26.0) | 324.8 mm (too long) |
| **20°** | **(241.0, 0, −51.3)** | **300.0 mm ✔** |
| 30° | (229.9, 0, −75.0) | 274.3 mm (too short) |
| 40° | (214.9, 0, −96.4) | 248.3 mm (too short) |

**The answer is θ = 20°.** That's all IK is. You could even write the code this way, by trying angles until the distance is 300:

```python
import numpy as np
R, r, L, l = 100, 35, 150, 300
x, y, z = 40, -25, -300
joint = np.array([x + r, y, z])
for deg in np.arange(-40, 90, 0.01):
    t = np.radians(deg)
    elbow = np.array([R + L*np.cos(t), 0, -L*np.sin(t)])
    if abs(np.linalg.norm(joint - elbow) - l) < 0.05:
        print("angle =", round(deg, 2))   # prints 20.0
        break
```

That version works, but it's slow: it checks thousands of angles for every point. The robot needs answers hundreds of times a second, so the draft uses algebra to jump straight to the answer.

## Where E, F and G come from (lines 28–30)

Start from "distance² = 300²", the same Pythagoras as above, written out:

```
(75 − 100 − 150·cos θ)²  +  (−25 − 0)²  +  (−300 + 150·sin θ)²  =  300²
```

In the code, `a = xa + r − R` is the first bracket's fixed part (75 − 100 = −25). When you multiply out the brackets:

- The cos²θ and sin²θ terms combine (cos² + sin² = 1) into a plain number.
- What's left is **some number × cos θ + some number × sin θ = some number**.

The code calls those three numbers E, F and G:

```
E = −2·a·L = −2 × (−25) × 150 =   7 500
F =  2·z·L =  2 × (−300) × 150 = −90 000
G = l² − a² − ya² − z² − L²   = −23 750
```

So the equation is just: `7500·cos θ − 90000·sin θ = −23750`.

## Solving it (line 33)

There's a standard trig identity for "A·cos θ + B·sin θ = C". It turns the two terms into one cosine, which you can then undo with `arccos`:

```
θ = atan2(F, E) ± arccos(G / √(E² + F²))
  = −85.24°   +   105.25°
  = 20.01°   ✔ (same as the table)
```

The `±` gives two angles: one with the elbow out (the real robot) and one with the elbow tucked under the base. The code uses `+` to get the elbow-out one.

## Line 31: the "out of reach" check

`G / √(E² + F²)` must be between −1 and 1, because `arccos` only accepts that range. If it isn't, no angle makes the rod 300 mm: the target is too far away. In the table, that would mean every row is "too long" or every row is "too short".

## Summary

| Code | Plain meaning |
|---|---|
| `xa, ya` (lines 25–26) | Rotate so this arm points along x |
| `a, E, F, G` (lines 28–30) | "Rod length = 300" written as A·cos θ + B·sin θ = C |
| `if abs(G) > ...` (line 31) | Is there any angle that works? |
| `t = atan2 + arccos` (line 33) | Jump straight to the angle (the table, but instant) |
