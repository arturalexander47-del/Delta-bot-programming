# How `delta_draft.py` works, line by line

See `dimensions_sketch.png` (same folder) for R, r, L, l and θ.

## The big idea

A Delta has three arms. Each servo turns an **upper arm** (length L). Each upper arm is joined to the moving plate by a **rod** (length l), which can swing freely at both ends.

- **Inverse kinematics (IK):** "I want the plate at (x, y, z). What angle does each servo need?"
- **Forward kinematics (FK):** "The servos are at these angles. Where is the plate?"

IK is what you use to move the robot. FK is used to check IK and, later, to work out where the robot actually is from the servo readings.

Both rely on one fact: **every rod must be exactly l long.**

---

## Lines 1–18: setup

```python
R = 100.0   # base radius
r = 35.0    # effector radius
L = 150.0   # upper arm
l = 300.0   # rods
ARMS = np.radians([0, 120, 240])
```

- The four numbers are the robot's dimensions in mm. Change these to match the CAD.
- `ARMS` holds the directions the three arms point, seen from above: 0°, 120° and 240°, evenly spaced. `np.radians` converts them because NumPy's sin and cos work in radians.
- Coordinates: (0, 0, 0) is the centre of the base plate. x and y are horizontal and z points up, so the plate below the base always has a **negative z**.

---

## Lines 21–35: `ik(x, y, z)`, position to angles

The function works out one arm at a time (the `for phi in ARMS` loop). The three arms are identical apart from the direction they point.

### Step 1: rotate so the arm points along x (lines 25–26)

```python
xa = x * np.cos(phi) + y * np.sin(phi)
ya = -x * np.sin(phi) + y * np.cos(phi)
```

This is a standard 2D rotation by −φ. It turns the whole picture so that the current arm lies along the +x axis. Then the same maths works for all three arms. `xa` is how far the target is "out along this arm", and `ya` is how far it is "sideways" from it. z does not change, because the rotation is about the vertical axis.

### Step 2: write "rod length = l" as an equation (lines 28–30)

In this rotated view, the arm moves in the x–z plane:

- The **elbow** (end of the upper arm) is at `(R + L·cos θ, 0, −L·sin θ)`.
- The **rod joint on the plate** is at `(xa + r, ya, z)`: the plate centre plus r outward along this arm.

The distance between these two points must be l:

```
(xa + r − R − L·cos θ)² + ya² + (z + L·sin θ)² = l²
```

Write `a = xa + r − R`, expand the squares, and collect the terms with θ. It simplifies to

```
E·cos θ + F·sin θ = G
with  E = −2·a·L,   F = 2·z·L,   G = l² − a² − ya² − z² − L²
```

That's exactly what lines 28–30 compute. Everything except θ is known now, so only θ is left to solve for.

### Step 3: check the point is reachable (lines 31–32)

`E·cos θ + F·sin θ` can never be bigger than `√(E² + F²)` (that's `np.hypot(E, F)`). If `G` is bigger than that, no angle works: the rod can't stretch that far. The code raises an error instead of returning nonsense.

### Step 4: solve for θ (line 33)

```python
t = np.arctan2(F, E) + np.arccos(G / np.hypot(E, F))
```

This is the textbook trick for `E·cos θ + F·sin θ = G`. Write the left side as a single cosine, `√(E²+F²)·cos(θ − β)` with `β = atan2(F, E)`. Then `θ = β ± acos(G / √(E²+F²))`.

The **±** gives two answers: the elbow pointing outward, or the elbow folded in under the base. The `+` sign picks **elbow out**, which is how a Delta is built.

### Step 5: tidy and store (line 34)

`arctan2(sin t, cos t)` wraps the angle into the range −180° to 180° (so you get 30°, not 390°). It's then converted to degrees and added to the list. After all three arms, the function returns `[θ1, θ2, θ3]`.

---

## Lines 38–55: `fk(t1, t2, t3)`, angles to position

### The trick: shrink the plate to a point (lines 41–44)

```python
d = R - r + L * np.cos(t)
c.append([d·cos φ, d·sin φ, −L·sin t])
```

The plate stays flat and never rotates; that's what the parallel rod pairs do. So you can slide every elbow **inward by r** and pretend all three rods meet at one point, the plate centre. Each shifted elbow `c[i]` is computed here: R out to the servo, plus L·cos θ further out, minus r, at height −L·sin θ.

Now the plate centre must be exactly **l away from all three points**. In other words, it lies on three spheres of radius l, one centred at each `c[i]`. FK means finding where the three spheres meet.

### Finding the meeting point (lines 45–53)

This is called **trilateration**, the same maths GPS uses.

1. **Build a convenient set of axes (lines 45–50).**
   - `ex` points from sphere 1 to sphere 2.
   - `ey` points towards sphere 3, at right angles to `ex`.
   - `ez` is perpendicular to both (`np.cross`).

   In these axes, sphere 1 is at the origin, sphere 2 is on the x axis and sphere 3 is in the x–y plane, which makes the equations simple. `i` and `j` are sphere 3's coordinates in the new axes.

2. **Solve in the new axes (lines 51–53).**
   - `px`: because all spheres have the same radius, the answer is exactly halfway between spheres 1 and 2.
   - `py`: comes from comparing the distances to spheres 1 and 3.
   - `pz`: from Pythagoras, `pz = √(l² − px² − py²)`.

3. **Pick the right one of the two answers (lines 54–55).**

   Three spheres meet at **two** points, mirror images above and below the plane of the elbows. `pz` could be + or −. The robot hangs *below*, so the code picks whichever answer has the lower z.

The function returns `[x, y, z]` of the plate centre in mm.

---

## Lines 58–63: quick self-test

Run `python3 delta_draft.py` and it:

1. Prints the plate position with all arms flat (θ = 0°). It should be straight below the centre: x = y = 0.
2. Runs IK on a target `(40, −25, −300)`.
3. Puts those angles back through FK. You should get the same target back. If you do, IK and FK agree with each other.

## What the draft leaves out

There are no joint limits, rod-swing limits or servo calibration. It's pure geometry. `delta_kinematics.py` adds the limits.
