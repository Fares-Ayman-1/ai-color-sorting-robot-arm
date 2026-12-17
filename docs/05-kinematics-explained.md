# 5. Kinematics explained

[← 4. How the code works](04-how-the-code-works.md) · [Docs index](README.md) · Next: [6. Why it is written this way →](06-why-it-is-written-this-way.md)

**Kinematics** is the geometry of the arm:

* **Forward kinematics (FK):** "the joints are at these angles — where is the gripper?"
* **Inverse kinematics (IK):** "I want the gripper *there* — what angles do I need?"

The sorter needs IK: the camera says where the object is, IK says how to reach it.
All of this is in [`kinematics.py`](../kinematics.py). The numbers in the examples are
from this build's real calibration.

## 1. The coordinate frame

Seen from **above**, the origin is the middle of the base, on the table:

* **x** — the direction the base points at its 0° pose ("forward")
* **y** — to the left
* **z** — up from the table

All distances are millimetres.

## 2. The joints and their angles

The arm is a chain: **base** (turns everything) → **shoulder** → **elbow** → **wrist
pitch** → gripper. Seen from the **side**, after the base has turned, the arm is a
2-D chain of three links in a vertical plane:

```
                    elbow
                     ●───────────┐
        upper_arm  ╱   forearm    ● wrist
                 ╱                │  gripper
     shoulder  ●                  │
               │                  ▼  fingertips (the point we steer)
   base_height │
 ══════════════╧══════════════════════════════  table
               ↑ base axis
```

| Joint | Angle meaning (real degrees, not servo numbers) |
|---|---|
| base | direction of the arm: 0 = forward, +90 = a quarter turn **left** |
| shoulder (`t1`) | upper arm above level: 0 = level, 90 = straight up |
| elbow (`t2`) | forearm relative to upper arm: 0 = straight line, −90 = bent **down** at a right angle |
| wrist (`t3`) | gripper relative to forearm: 0 = straight line, −90 = bent down |
| **pitch** | `t1 + t2 + t3` = direction of the gripper; **−90 = pointing straight down** |

The gripper **roll** servo (channel 4) only turns the fingers around the gripper's own
axis. It does not change where the fingertips are, so it is **not part of the chain**:
every computed move simply holds it at one value (180, fingers opening left/right).

The five lengths (axis to axis) for this arm:

| Length | mm | from → to |
|---|---|---|
| `base_height` | 100 | table → shoulder axis |
| `shoulder_offset` | 0 | base axis → shoulder axis, horizontally |
| `upper_arm` | 135 | shoulder axis → elbow axis |
| `forearm` | 130 | elbow axis → wrist axis |
| `gripper` | 105 | wrist axis → middle of the fingertips |

## 3. Servo number ↔ real angle

A servo number (0–180) is **not** a real angle: the horn may be mounted at any
position, the joint may turn the other way, and one servo degree may not be one real
degree. So each joint is calibrated with **two reference poses** whose real angle is
easy to see — "upper arm straight up" (90°) and "upper arm level" (0°) — and a straight
line is drawn through them:

```
joint_angle = angle_a + (servo − servo_a) × (angle_b − angle_a) / (servo_b − servo_a)
```

`joint_to_servo()` is the same line solved the other way. This build's reference pairs
`[servo, real angle]`:

| Joint | pose A | pose B | so 1 servo step ≈ |
|---|---|---|---|
| base | `[117, 0]` | `[18, 90]` | −0.91° (turns the other way) |
| shoulder | `[123, 90]` | `[27, 0]` | +0.94° |
| elbow | `[36, 0]` | `[120, −90]` | −1.07° |
| wrist | `[97, 0]` | `[16, −90]` | +1.11° |

Note how the signs differ — exactly why you cannot assume "servo 90 = straight".

## 4. Forward kinematics

In the side view, add up the three links. With `t12 = t1 + t2` and `t123 = t1 + t2 + t3`:

```
r = shoulder_offset + upper_arm·cos(t1) + forearm·cos(t12) + gripper·cos(t123)
z = base_height     + upper_arm·sin(t1) + forearm·sin(t12) + gripper·sin(t123)
```

`r` is the horizontal distance from the base axis. The base angle then turns that
into the table frame:

```
x = r·cos(base)        y = r·sin(base)
```

That is all of `fk_angles()`. `fk()` first converts servo numbers into real angles.

## 5. Inverse kinematics

We want the fingertips at `(x, y, z)` with the gripper at tilt `pitch`.

**Base** — just point at the target:

```
base = atan2(y, x)          r = √(x² + y²)
```

**Wrist point** — the fingertips are `gripper` mm along the gripper direction, so
step back from the target to find where the wrist axis must be:

```
rw = r − gripper·cos(pitch)          zw = z − gripper·sin(pitch)
```

**Shoulder and elbow** — now it is a triangle: shoulder axis, elbow axis, wrist axis.
Let `dx = rw − shoulder_offset`, `dz = zw − base_height`. The **law of cosines** gives
the elbow:

```
cos(t2) = (dx² + dz² − upper_arm² − forearm²) / (2 · upper_arm · forearm)
t2 = −acos(...)            ← the minus sign picks "elbow up, forearm bending down"
```

If `|cos(t2)| > 1` the triangle cannot close: the point is **too far or too close**.
Then the shoulder:

```
t1 = atan2(dz, dx) − atan2(forearm·sin(t2), upper_arm + forearm·cos(t2))
```

**Wrist** — whatever is left to make the gripper tilt come out right:

```
t3 = pitch − t1 − t2
```

### Choosing the tilt

For picking up blocks the best grip comes **straight down** (pitch −90°). That is not
always reachable (far away, the arm is too short to point down). So `ik()` tries
`−90, −85, −80, … −45` in order and takes the first solution that:

1. exists (the triangle closes),
2. keeps the **elbow at least 15 mm above the table**,
3. needs servo numbers **inside 0–180** for every joint.

If none works, it returns the reason ("out of reach", "elbow too low", or "shoulder
servo would need 197 (range 0..180)"), which `kin_sort.py` shows on the screen.

### Worked example (real numbers)

A yellow block at camera pixel **(278, 230)**:

| Step | Result |
|---|---|
| pixel → table (homography, §6) | x = 174.6, y = 26.4 mm |
| grab height (§7) | z = 13.1 mm |
| base = atan2(26.4, 174.6) | 8.6° ; reach r = 176.6 mm |
| wrist point, pitch −90° | rw = 176.6, zw = 13.1 + 105 = 118.1 mm |
| cos(t2) | −0.103 → elbow t2 = −95.9° |
| shoulder t1 | 52.6° |
| wrist t3 = −90 − 52.6 + 95.9 | −46.7° |
| → servo numbers | base **108**, shoulder **83**, elbow **126**, wrist **55**, roll 180 |

Those are exactly the numbers the real arm was sent for that pick (seen in its
`--record` log, `moves.txt`, step "down to object").
The "above" pose is the same calculation 60 mm higher (`above_mm`):
shoulder 97, elbow 117, wrist 34.

## 6. Camera pixel → table millimetres (homography)

The table is flat, so every pixel of it maps to one table point. For a flat plane
this mapping is a **homography**: a 3×3 matrix `H` with

```
[x·w, y·w, w]ᵀ = H · [u, v, 1]ᵀ          (u, v) = pixel,  (x, y) = mm
```

It handles a camera that is a bit tilted or off-centre. Four point pairs are enough to
find `H`; more points (this build: 6) average out errors. OpenCV does it:
`cv2.findHomography(pixels, table_mm)`.

**Where do the table positions come from?** Not from a ruler. During calibration you
put a block on the table, the camera notes its pixel, and then you steer the gripper
down around it by hand. The arm's own **forward kinematics** says where the gripper is
— that is the block's position. Each such "camera point" is one (pixel, x y z) pair.

**Why this is clever:** any small error in the lengths or reference poses makes FK a
little wrong — but it is wrong *the same way* during calibration and during sorting.
IK is the exact inverse of FK, so the arm returns to the servo numbers you taught, and
most of the error cancels inside the calibrated area. The fit error per point is shown
in the calibration window (this build: 0.6–4.5 mm).

## 7. Grab height that follows the reach

Every camera point also has a z (the height FK says the fingertips were at). The
blocks all sat on the same table, so z should be the same everywhere. It wasn't:

| Reach | FK height of the taught grab |
|---|---|
| 97–127 mm | 4–8 mm |
| 247–256 mm | 20–25 mm |

The height rises with reach (correlation 0.96): a small error in the model makes the
far points look higher. Using one average height (13.9 mm) would push the gripper
~14 mm into the table at the far edge. So `fit_grasp_height()` fits a straight line

```
z = z0 + slope × reach          (this build: z = −6.3 + 0.110 × reach)
```

through the points, and `grasp_z_at()` uses it — clamped to 20 mm beyond the taught
reach range so it never guesses wildly. Result at the taught points: error ≤ 4 mm
instead of up to 14 mm.

## 8. Is the object inside the calibrated area?

The homography is only trustworthy near the points it was fitted on. `inside_area()`
builds the outline (convex hull) of the camera points' pixels and accepts objects
inside it or up to 40 px outside. `kin_sort.py` draws that outline as a dotted line.
To sort over a bigger area, add camera points there.

Next: [6. Why it is written this way →](06-why-it-is-written-this-way.md)
