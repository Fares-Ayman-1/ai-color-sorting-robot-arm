# 3. Build it step by step (from scratch)

[← 2. Software setup](02-software-setup.md) · [Docs index](README.md) · Next: [4. How the code works →](04-how-the-code-works.md)

Build the robot in small steps, and **test each step before the next one**. When
something breaks, you then know it is the last thing you added. This is also the order
in which this project was really built.

Every step has: **Goal**, **Do**, **Check** (how you know it worked). If a check fails,
look in [7. Troubleshooting](07-troubleshooting.md).

| Step | You end up with | Time (about) |
|---|---|---|
| 1 | software installed | 20 min |
| 2 | the Uno answers commands | 10 min |
| 3 | one servo moves from the keyboard | 30 min |
| 4 | every servo has safe limits | 30 min |
| 5 | the arm is assembled and every joint moves | 1–2 h |
| 6 | the table is laid out and fixed | 30 min |
| 7 | home and the four bowl poses are saved | 20 min |
| 8 | the camera sees and names objects | 20 min |
| 9 | the arm is measured | 15 min |
| 10 | kinematics calibrated and tested | 30–45 min |
| 11 | the robot sorts | — |
| 12 | your work is saved | 5 min |

---

## Step 1 — Software

**Goal:** Python, the libraries and the Arduino IDE installed.
**Do:** follow [2. Software setup](02-software-setup.md) parts 1 and 2.
**Check:** this prints three version numbers without an error:

```powershell
python -c "import serial, cv2, numpy; print(serial.VERSION, cv2.__version__, numpy.__version__)"
```

## Step 2 — The Uno answers

**Goal:** the firmware is on the Uno and you can talk to it.
**Do:** upload `servo_control/servo_control.ino` (Arduino IDE → Upload). Open the
Serial Monitor (9600 baud, Newline).
**Check:** you see `ready. type: <ch> <deg> ...`, and typing `show` lists 16 channels.

## Step 3 — First servo

**Goal:** one servo moves, powered correctly.
**Do:**

1. Wire the Uno to the PCA9685, and the two supplies through the power rail (with the
   capacitor) to `V+`/`GND` — see [1. Parts and wiring](01-parts-and-wiring.md). Power strip
   still **off**.
2. With no servo plugged in, switch the power strip on and measure `V+` to `GND`: it must be
   5.5 to 6.0 V. Switch it off again.
3. Plug **one** servo (no arm attached yet) into channel **1**.
4. Switch the power strip on. In the Serial Monitor type `1 90`, then `1 60`, then `1 120`.

**Check:** the servo turns smoothly each time and the Uno replies `ch 1 -> 60 deg`.
It must not shake or buzz when it stands still.

## Step 4 — Safe limits for every servo

**Goal:** each servo knows how far it may go.
**Do:** for every servo, before it is built into the arm, follow
[2. Software setup → part 4](02-software-setup.md#4-find-each-servos-safe-range-limits):
find `min` and `max` with `pulse`, save with `limit`.
Do the **gripper again after assembly**: its useful range is only where the fingers move.
**Check:** `show` lists your limits; they are still there after unplugging the Uno.

## Step 5 — Assemble the arm

**Goal:** a complete arm where every joint moves from the keyboard.
**Do:**

1. Before you screw a servo horn onto a joint, send the servo to the **middle**
   (`<ch> 90`) and mount the joint in the middle of its useful travel. Then it can move
   both ways.
2. Plug the servos into the channels in
   [the channel table](01-parts-and-wiring.md#servo-channels): 0 base, 1 shoulder,
   2 elbow, 4 gripper roll, 7 wrist pitch, 8 gripper.
3. Close the Serial Monitor and run:

```powershell
python arm_control.py
```

**Check:** each key pair moves the right joint: ← → base, ↑ ↓ shoulder, A D elbow,
S W roll, J L wrist, Z X gripper. Note which way the gripper opens.
If the arm shakes with several servos moving, the supply voltage is dipping: check the
capacitor, or add a second one beside it (this happened here, see [why](06-why-it-is-written-this-way.md#power-and-capacitors)).

## Step 6 — Lay out the table

**Goal:** everything has a fixed place.
**Do:** white board flat on the table; arm base at one edge; camera on a stand looking
**straight down** at the pick area; four bowls around the pick area within reach.
Decide which bowl is red, green, yellow and other. Tape everything down. Route the
webcam cable away from the arm.
**Check:** nothing moves when you push it lightly. Anything that moves later means
re-doing steps 7–10.

## Step 7 — Save home and the four bowl poses

**Goal:** `poses.json` has `home`, `red`, `green`, `yellow`, `other`.
**Do:**

```powershell
python arm_control.py --record home red green yellow other
```

Move the arm with the keys, and press **P** to save each pose in turn:

* **home** — the arm folded up and back, **out of the camera's view** of the pick area.
  Every pick starts and ends here, and the empty table is learned with the arm here.
* **red / green / yellow / other** — the open gripper above the middle of that bowl,
  low enough that a block falls in, high enough not to touch the rim.

**Check:** `python arm.py list` shows the five poses. Then quit `arm_control.py` (q) and
test the path to a bowl the way the sorter will drive it — shoulder up, turn, shoulder
down ([why](06-why-it-is-written-this-way.md#the-carry-path)). Hand on the switch of the power strip:

```powershell
python -c "import sort; from arm import Arm, load_poses; p = load_poses(); a = Arm(); sort.carry(a, p, 'home'); sort.carry(a, p, 'red'); sort.carry(a, p, 'home'); a.close()"
```

Repeat with `green`, `yellow`, `other`. If the gripper comes near a rim, record that bowl
pose again a little higher. (Don't test with `G` in `arm_control.py`: it moves one servo
after another in channel order, which can lower the arm before it reaches out — exactly
the sweep that knocked bowls over in this build.)

## Step 8 — Camera and work area

**Goal:** the camera finds objects in the pick area and names their colour.
**Do:**

```powershell
python detect.py 0
```

(`0` is the camera number; if you see the laptop camera, close it and try `1`.)

1. Press **r**, drag a box around the **pick area only** (not the bowls, not the arm),
   press Enter. It is saved in `vision.json`.
2. With the arm at home and the box empty, press **b** (learn the empty table).
3. Put blocks in the box one by one.

**Check:** each block gets a box with the right colour name (`red`, `green`, `yellow`;
blue/white/other → `other`). One block = `objects: 1`. Press `q` to quit.

## Step 9 — Measure the arm

**Goal:** the five lengths in millimetres.
**Do:** with a ruler, measure from the **centre of one joint's turning axis** (the
servo shaft or the screw it turns on) to the next:

| Length | From → to |
|---|---|
| `base_height` | table surface → shoulder axis |
| `shoulder_offset` | base turning axis → shoulder axis, sideways (0 if it is right above the base axis) |
| `upper_arm` | shoulder axis → elbow axis |
| `forearm` | elbow axis → wrist-pitch axis |
| `gripper` | wrist-pitch axis → the middle of the fingertips, where a block is held |

**Check:** write them down. This build: 100, 0, 135, 130, 105. A few millimetres of
error is fine — the calibration absorbs most of it ([why](05-kinematics-explained.md#6-camera-pixel--table-millimetres-homography)).

## Step 10 — Calibrate the kinematics

**Goal:** a complete `kinematics.json`, and the arm reaching blocks the camera sees.
**Do:**

```powershell
python kin_calibrate.py 0
```

1. **Lengths:** type the five numbers in the terminal.
2. **Joint poses (keys 1–8):** in the video window, move the arm into each pose on the
   checklist, then press its number. A phone level app on the link helps for "level"
   and "straight up".

   | Key | Pose |
   |---|---|
   | 1 | base: arm points along one edge of the board (this is "forward") |
   | 2 | base: from there a quarter turn **left** (anticlockwise seen from above) |
   | 3 | shoulder: upper arm straight **up** |
   | 4 | shoulder: upper arm **level**, reaching forward (lift the forearm so it clears the table) |
   | 5 | elbow: upper arm up, forearm **also straight up** |
   | 6 | elbow: upper arm up, forearm **level**, pointing forward |
   | 7 | wrist (J/L): forearm level, gripper **in line** with it |
   | 8 | wrist (J/L): forearm level, gripper pointing straight **down** |

   Keep the roll (S/W) at the value your poses use (this build: 180) while doing 7–8.
3. **Camera points (6–9):** arm at home, table empty → **b**. Then for each point: put
   one block down → **SPACE**; steer the open gripper down **around** the block, exactly
   as it should grab it → **Enter**; **h** to go home; move the block. Spread the points
   over the whole pick area: corners, near the base, far from the base, middle.
4. **Gripper:** open it wide enough for a block → **o**; close it **firmly** on a block → **k**.
5. **Test:** block on the table, arm at home → **t** (goes above it) → **y** (goes down).

**Check:** the checklist says `READY`, the fit error is a few mm, and after `y` the
open gripper is around the block. Test near, far, left and right.

## Step 11 — Sort!

**Goal:** the robot sorts by colour.
**Do:** hand on the switch of the power strip.

```powershell
python kin_sort.py 0
```

Wait for `put blocks down`, put one block in the dotted area and take your hand away.
The arm picks it by itself. When that works, put down several at once, about one and a
half block widths apart: it sorts them one after another. For the first runs you can add `--manual`: then it shows
`yellow at (175, 26) mm - press g` and waits for **g** before every pick.

**Check:** the block ends up in the right bowl. Then put a hand at the edge of the picture
while the arm moves: it stops, shows `hand in view - waiting`, and goes on after you leave. To see exactly what the arm did, run
with `--record` and open `recordings/<time>_<colour>/sheet.jpg`.

## Step 12 — Save your work

**Goal:** a saved version you can go back to.
**Do:**

```powershell
git add -A
```

```powershell
git commit -m "calibrated and sorting"
```

**Check:** `git log` shows your version. `kinematics.json` and `poses.json` are your
calibration — if you ever break them, `git checkout -- kinematics.json` brings them back.

---

## When you change something later

| You changed… | Redo |
|---|---|
| the camera moved / was bumped | step 10, part 3 (camera points: delete with `n`, add new) |
| a bowl moved | step 7 for that bowl (`python arm_control.py --record red`) |
| a servo horn was re-mounted | step 10, parts 2 and 3 for that joint |
| a servo was replaced | step 4 for it, then step 10 parts 2–3 |
| the gripper slips | step 10 part 4: press `k` with the gripper closed tighter |

Next: [4. How the code works →](04-how-the-code-works.md)
