# Delta robot kinematics, worked through with real numbers

This file matches `delta_draft.py`. The step numbers (1)–(9) are the same numbers used in the code comments.

Dimensions used throughout: **R = 110, r = 35, L = 150, l = 300 mm**. These are placeholders until the real robot is measured.

Contents:
1. The setup (points and the one rule)
2. IK worked example: target (40, −25, −300) → angles
3. FK worked example: angles (30°, 40°, 50°) → position
4. Other ways to do IK and FK, and why online sources look different
5. Sources

---

## 1. The setup

**Frame.** The origin is at the centre of the base plate. z points up, so the moving plate has negative z.

**Arms.** The three arms point at φ = 0°, 120° and 240° (seen from above). The servo angle θ is 0 when the upper arm is horizontal, and positive when it points down.

Each arm has three joints, from top to bottom:

```
A  servo shaft (fixed) = ( R cosφ ,             R sinφ ,             0      )
B  elbow               = ( (R + L cosθ) cosφ ,  (R + L cosθ) sinφ ,  −L sinθ )
C  plate joint         = ( x + r cosφ ,         y + r sinφ ,         z      )
```

**The one rule.** The rod is rigid, so the elbow is always exactly l from the plate joint:

```
|B − C|² = l²        for each of the 3 arms                          (1)
```

IK and FK both just solve rule (1). In IK the unknown is θ. In FK the unknown is (x, y, z).

---

## 2. IK worked example

**Given:** plate at **(x, y, z) = (40, −25, −300) mm**.
**Want:** θ₁, θ₂, θ₃.

Every arm goes through the same four steps. The table puts the three arms side by side, so you can follow one column from top to bottom.

### Step (2): rotate so the arm lies along x

```
xa =  x cosφ + y sinφ        (how far out along this arm)
ya = −x sinφ + y cosφ        (how far sideways from this arm)
```

| | Arm 1 (φ = 0°) | Arm 2 (φ = 120°) | Arm 3 (φ = 240°) |
|---|---|---|---|
| cosφ, sinφ | 1, 0 | −0.5, 0.8660 | −0.5, −0.8660 |
| xa | 40 | −41.651 | 1.651 |
| ya | −25 | −22.141 | 47.141 |

Arm 1 points along x already, so nothing changes. For arm 2: xa = 40(−0.5) + (−25)(0.8660) = −20 − 21.651 = −41.651.

In the rotated view, B = (R + L cosθ, 0, −L sinθ) and C = (xa + r, ya, z).

### Step (3): write rule (1) as E cosθ + F sinθ = G

Write out (1) in the rotated view:

```
(xa + r − R − L cosθ)² + ya² + (z + L sinθ)² = l²
```

Let a = xa + r − R. Expand the brackets and use cos²θ + sin²θ = 1. Then move everything without θ to the right:

```
E cosθ + F sinθ = G
E = −2aL      F = 2zL      G = l² − a² − ya² − z² − L²               (3)
```

| | Arm 1 | Arm 2 | Arm 3 |
|---|---|---|---|
| a = xa + 35 − 110 | −35 | −116.651 | −73.349 |
| E = −2a(150) | 10 500 | 34 995.2 | 22 004.8 |
| F = 2(−300)(150) | −90 000 | −90 000 | −90 000 |
| G | −24 350 | −36 597.6 | −30 102.4 |

Arm 1's G in full: 300² − 35² − 25² − 300² − 150² = 90 000 − 1 225 − 625 − 90 000 − 22 500 = −24 350.

So arm 1's equation is **10 500 cosθ − 90 000 sinθ = −24 350**. Only θ is unknown.

### Step (4): turn it into a quadratic

Substitute t = tan(θ/2). Two standard identities then hold:

```
cosθ = (1 − t²)/(1 + t²)        sinθ = 2t/(1 + t²)
```

Put these into (3) and multiply by (1 + t²). This gives an ordinary quadratic in t:

```
(G + E) t² − 2F t + (G − E) = 0
t = ( F ± √(E² + F² − G²) ) / (G + E)                                (4)
```

| | Arm 1 | Arm 2 | Arm 3 |
|---|---|---|---|
| E² + F² − G² | 7.617 × 10⁹ | 7.985 × 10⁹ | 7.678 × 10⁹ |
| √ of that | 87 277.3 | 89 360.4 | 87 624.5 |
| G + E | −13 850 | −1 602.4 | −8 097.6 |
| t (+ sign) | 0.19658 | 0.39916 | 0.29336 |
| t (− sign) | 12.80 | 111.9 | 21.92 |

Arm 1 with the + sign: t = (−90 000 + 87 277.3) / (−13 850) = 0.19658.

- If E² + F² − G² were negative, there would be no square root and no answer. **The target would be out of reach.**
- There are two answers. The + sign is the elbow pointing out (the real robot). The − sign is the elbow folded in.

### Step (5): back to the angle

```
θ = 2 arctan(t)                                                      (5)
```

| | Arm 1 | Arm 2 | Arm 3 |
|---|---|---|---|
| θ (+ sign, used) | **22.24°** | **43.52°** | **32.70°** |
| θ (− sign, ignored) | 171.1° | 179.0° | 174.8° |

### Check

Use θ₁ = 22.24° to find arm 1's elbow:

```
B = (110 + 150 cos22.24°,  0,  −150 sin22.24°) = (248.84, 0, −56.78)
C = (40 + 35, −25, −300)                         = (75, −25, −300)
|B − C| = √(173.84² + 25² + 243.22²) = 300.0  ✔
```

The rod is exactly 300 mm, so the angle is right. `ik(40, -25, -300)` in the code prints [22.24, 43.52, 32.70].

---

## 3. FK worked example

**Given:** servo angles **θ = (30°, 40°, 50°)**.
**Want:** plate position (x, y, z).

### Step (6): shrink the plate to a point

Rule (1) says the plate joint C is l from the elbow B. Since C = P + r(cosφ, sinφ, 0), move that r over to the elbow side. The plate centre P is then l from a point D:

```
D = ( (R − r + L cosθ) cosφ ,  (R − r + L cosθ) sinφ ,  −L sinθ )     (6)
```

The angles are known, so each D is just three numbers. **P lies on a sphere of radius 300 around each D.** P is where the three spheres meet.

| | Arm 1 (30°) | Arm 2 (40°) | Arm 3 (50°) |
|---|---|---|---|
| d = 75 + 150 cosθ | 204.904 | 189.907 | 171.418 |
| D = (d cosφ, d sinφ, −150 sinθ) | (204.904, 0, −75) | (−94.953, 164.464, −96.418) | (−85.709, −148.452, −114.907) |
| w = X² + Y² + Z² | 47 610.6 | 45 361.0 | 42 587.7 |

### Step (7): subtract the spheres → two flat equations

Each sphere, multiplied out, is:

```
x² + y² + z² − 2Xx − 2Yy − 2Zz + w = l²
```

Subtract sphere 1 from sphere 2, and sphere 1 from sphere 3. The x² + y² + z² and l² terms cancel, which leaves two linear equations:

```
2(X₂−X₁)x + 2(Y₂−Y₁)y + 2(Z₂−Z₁)z = w₂ − w₁
2(X₃−X₁)x + 2(Y₃−Y₁)y + 2(Z₃−Z₁)z = w₃ − w₁                         (7)
```

With the numbers:

```
−599.714 x + 328.928 y − 42.836 z = −2 249.6
−581.226 x − 296.905 y − 79.813 z = −5 022.9
```

### Step (8): x and y in terms of z

Treat z as known, then solve those two equations simultaneously for x and y:

```
x = −0.10554 z + 6.2834
y = −0.06220 z + 4.6170                                              (8)
```

### Step (9): put into sphere 1 → quadratic in z

Substitute (8) into sphere 1, (x − 204.904)² + y² + (z + 75)² = 300², and multiply out:

```
1.01501 z² + 191.352 z − 44 903.6 = 0                                (9)
z = −324.75   or   z = +136.23
```

There are two answers: the plate hanging below the elbows, or its mirror image above them. **The robot hangs down, so take z = −324.75.**

From (8): x = −0.10554(−324.75) + 6.2834 = **40.56** and y = −0.06220(−324.75) + 4.6170 = **24.82**.

**Answer: P = (40.56, 24.82, −324.75) mm.**

### Check

- The distance from P to each of D₁, D₂ and D₃ is 300.0 ✔
- `ik(40.56, 24.82, -324.75)` gives back [30, 40, 50] ✔

---

## 4. Other ways to do IK and FK

Yes, there are several ways. They all solve the same rule (1), so for the same robot they give the same numbers. They only differ in the algebra used to get there. This is why it is hard to find a source that matches ours line for line.

### IK methods

| Method | Idea | Where it appears |
|---|---|---|
| **A. Tan half-angle** (ours) | Write (1) as E cosθ + F sinθ = G, substitute t = tan(θ/2), and solve the quadratic. | Williams (2016) uses exactly this: E cosθ + F sinθ + G = 0, then t = tan(θ/2). |
| **B. Harmonic form** | Same E, F, G, but solve with θ = atan2(F, E) ± arccos(G / √(E² + F²)). Gives an identical answer. | Standard trig identity. Our earlier draft used it. |
| **C. Two circles in the arm's plane** | The elbow moves on a circle (radius L) around the shaft. The rod end sweeps a sphere (radius l) around the plate joint, which cuts the arm's plane in a circle. The elbow is where the two circles meet. | Zavatsky tutorial (2009), working in the YZ plane. |
| **D. Line meets sphere** | A geometric construction that reduces to a quadratic in the elbow height, then θ = arcsin(height / L). | Zsombor-Murray (2004). |
| **E. Numerical** | Let a solver try angles until the rod is exactly l. | `delta_simple.py` (SciPy fsolve). |

### FK methods

| Method | Idea | Where it appears |
|---|---|---|
| **A. Subtract spheres → quadratic in z** (ours) | Steps (6)–(9). | Williams (2016) gives x = dz + e, y = Dz + E, then a quadratic in z. The Zavatsky tutorial code does the same. |
| **B. Quadratic in x instead** | Same idea, but eliminate y and z and solve for x. | Zsombor-Murray (2004). |
| **C. Trilateration** | Build a new x, y, z frame on the three sphere centres, then use a known formula for where three spheres meet. | General three-sphere intersection. Williams refers to it in an appendix (not read). |
| **D. Numerical** | Let a solver try positions until all three rods are l. | `delta_simple.py`. |

### Why the online sources look different

1. **Different letters.** The meanings are the same; only the names change:

| Ours | Zavatsky | Williams |
|---|---|---|
| L (upper arm) | rf | L |
| l (rod) | re | l |
| R (base centre → shaft) | f = base triangle side; R = f / (2√3) | s_B, w_B |
| r (plate centre → joint) | e = plate triangle side; r = e / (2√3) | s_P, w_P |

   Zavatsky and Williams describe the plates by **triangle side length**. We describe them by **centre-to-joint distance**. The formula is distance = side / (2√3).

2. **Different arm positions.** Ours has arm 1 along +x. Zavatsky's arm 1 is on the −y side.
3. **Different z direction.** Ours has z up (the plate is negative). Williams' examples have the plate at positive z.
4. **Elbow-out branch.** Every source picks the elbow-out branch. Williams calls it "knees kinked out".

When you compare with a source, first translate its letters, arm positions and z direction into ours. The steps then line up.

---

## 5. Sources

**Where the derivation in this file comes from.** I derived it myself from rule (1), using standard methods: a rotation, the tan half-angle substitution, and subtracting sphere equations. I then checked each method against the published sources below. The numbers above come from running `delta_draft.py`. Cite the published sources in the report, not this file.

1. **R. L. Williams II**, "The Delta Parallel Robot: Kinematics Solutions", Ohio University, internet publication, 2016. https://people.ohio.edu/williams/html/PDF/DeltaKin.pdf
   - Contains the same IK method as ours (E cosθ + F sinθ + G = 0 and tan half-angle) and the same FK method (x and y linear in z, then a quadratic). It has its own worked examples for an ABB FlexPicker.
   - The document's own citation line says January 2016, but its title page says October 2016.
2. **P. J. Zsombor-Murray**, "Descriptive Geometric Kinematic Analysis of Clavel's 'Delta' Robot", McGill University, Centre for Intelligent Machines, 2004. https://core.ac.uk/download/357237698.pdf
   - The geometric approach: IK via line–sphere intersection, FK via three spheres reduced to a quadratic in x.
3. **M. Zavatsky ("mzavatsky")**, "Delta robot kinematics", Trossen Robotics Community tutorial, 2009. Mirror: https://hypertriangle.com/~alex/delta-robot-tutorial
   - A beginner-friendly version with C code. IK uses the two-circles method, and FK subtracts spheres. It is based on Zsombor-Murray. It is a forum post, so use it for understanding, and cite Williams or Zsombor-Murray in the report.
4. **R. Clavel**, "Conception d'un robot parallèle rapide à 4 degrés de liberté", PhD thesis, EPFL, Lausanne, 1991. This is the original Delta robot. Patent: R. Clavel, US 4,976,582, "Device for the movement and positioning of an element in space", 1990.
   - Cited by Williams and by https://en.wikipedia.org/wiki/Delta_robot. Not read directly. It is the reference for "who invented it", not for the equations.

Note: the earlier version of this file cited "Clavel (1988)". The verified reference is the 1991 thesis and the 1990 patent above.
