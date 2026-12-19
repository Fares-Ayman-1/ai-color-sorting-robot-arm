# 6. Why it is written this way

[← 5. Kinematics explained](05-kinematics-explained.md) · [Docs index](README.md) · Next: [7. Troubleshooting →](07-troubleshooting.md)

This page explains the **decisions** behind the code, and the real problems that led to
them. Many of them were found by testing on the real arm and watching it on camera.

## How the code was developed

The robot was built **one working step at a time**, in this order:

1. A traffic light on the Uno (pins 7/6/5) — proves the board, cable and upload work.
2. The PCA9685 and one servo; then calibration of each servo's safe range.
3. All six servos with keyboard control; fixing the shaking (capacitors).
4. Saved poses (`arm_control.py`, `poses.json`).
5. Vision: finding objects, their position and colour (`detect.py`).
6. A first sorter with **fixed** poses: one pick spot and four bowls (`sort.py`, and
   `sort_fixed.py` in the original project). The camera only read the colour.
7. A safe carry path, after phone videos showed the arm knocking bowls over.
8. Smooth motion in the firmware.
9. Real kinematics (`kinematics.py`, `kin_calibrate.py`, `kin_sort.py`): pick anywhere.
10. Recording runs on camera (`--record`) to check every pick.

Each step was tested on the hardware before the next one. Code that could be tested
without the arm was tested that way first: `--dry` runs that print moves instead of
sending them, a fake arm and fake camera for the recorder, and a simulated arm with
deliberately wrong measurements to check the kinematics and calibration maths.

General rules the code follows:

* **One file, one job.** Firmware moves servos; `arm.py` talks to it; `detect.py` sees;
  `kinematics.py` does geometry; the programs combine them.
* **Measured things live in JSON files, not in the code.** `poses.json`,
  `kinematics.json` and `vision.json` can be re-made without touching code, and you can
  read them.
* **Few dependencies.** Python + pyserial + OpenCV + numpy. The firmware needs no extra
  Arduino library.
* **Tell the user what to do.** Error messages say the fix: "Close the Serial Monitor",
  "outside the calibrated area", "shoulder servo would need 197".

## Laptop + Arduino Uno + PCA9685

* The **laptop** does the heavy work (camera, OpenCV, maths). No Raspberry Pi needed.
* The **Uno** does the real-time part: steady servo motion that a Windows program could
  not time reliably.
* The **PCA9685** generates the servo pulses in hardware for 16 channels, so the pulses
  never jitter, and it takes the servo power from its own `V+` input. A servo pulled
  straight from the Uno's pins and 5 V would brown out the Uno.

## A simple text protocol

Commands are plain text lines (`1 90`, `m 0 115 1 168`) at 9600 baud:

* you can type them by hand in the Serial Monitor — the best debugging tool there is;
* Python only formats a string and waits for one reply line;
* the reply comes **after** the move has finished, so the PC never has to guess timing.

## Limits in EEPROM, angles in degrees

Pushing a servo past its mechanical end makes it stall, heat up, and pull the supply
voltage down for every other servo. So each channel's safe range is measured once and
stored **in the Uno itself** (EEPROM): every program, now and later, is protected, and
Python can simply say "0–180" without knowing microseconds.

## Power and capacitors

With three servos the arm started to shake and twitch, even though each servo was fine
alone. The cause: the servo supply (one 5 V supply then) dips for a moment when several
servos start at once. A 1000 µF capacitor across `V+`/`GND` fixed it; with more servos the shaking came
back and a second 1000 µF fixed it again. Once a "broken" servo turned out to be fine —
it was the voltage dips. Lesson: **check the power first** when servos misbehave.

The power side was changed later: two supplies in series (about 6.1 V) instead of one 5 V
supply, a breadboard rail, one capacitor, and no switch in the servo wire. The higher voltage
gives a little more room before a dip matters, but the thin rail takes some of it away again.
If the shaking returns, the first things to try are the second capacitor and thick wires
straight to the screws ([details](01-parts-and-wiring.md#the-breadboard-rail-is-the-weak-point)).

## Smooth motion

The first firmware moved **one servo at a time** at a constant speed. Every pose change
was a chain of single-joint moves: robotic, slow, and jerky at each start and stop.
A webcam recording of the motion confirmed the stop–start.

The `m` command fixes both problems:

* all joints move **together** and arrive at the **same moment** (time set by the
  biggest move), so the gripper follows one smooth path;
* a **cosine ease** (slow → fast → slow) removes the jerk at the start and end.

The test move went from 7.2 s to 5.9 s and looked much calmer.

## Not snapping at start-up

Every time a Python program opens the serial port, the Uno **resets** and forgot where
the servos were — so the first move jumped at full speed. The PCA9685 has its own power
and keeps sending the last pulses during the Uno's reset. So the firmware now reads the
pulses back from the PCA9685 on start-up and continues from there. (Verified: `show`
right after a reset listed the home pose's pulses.)

## The carry path

The first sorter moved joints in channel order: base, shoulder, elbow, wrist. Two
recorded runs showed what that does:

1. **Run 1:** after picking, the arm turned the base while the gripper was only 2–3 cm
   above the table, hit the bowl from the side, pushed it away, and the block bounced
   back across the board.
2. **Run 2** (after a first fix: "fold up, turn, come down in channel order"): on the way
   down the shoulder lowered first with the elbow still folded, the gripper came down on
   a nearby bowl, and then the elbow straightened at table height and swept two glass
   bowls off the board.

The rule that works: **shoulder up first, turn and reach while high, shoulder down
last.** Then the gripper always arrives **from above**. That is `sort.carry_joints()`,
and every program uses it.

## Fixed poses first, then kinematics

The first goal was an MVP (minimum working product): four saved bowl poses and one
fixed pick spot. It proved the whole chain (camera colour → bowl) quickly. Its limit:
the object had to be put exactly on the pick spot — a tall or slightly off-centre block
was hit by a finger and fell over (seen on camera).

Two ways to pick **anywhere** were possible:

| Option | Pros | Cons |
|---|---|---|
| teach ~9 spots by hand and interpolate | no measuring | only works inside the taught spots; not real kinematics |
| **real kinematics** (chosen) | computes any reachable point; understandable maths | needs 5 lengths and 8 reference poses |

## Reference poses instead of "servo 90 = straight"

Servo horns are mounted at random spline positions, some joints turn the other way,
and one servo step is not exactly one degree (this build: from −0.91° to +1.11°). Two
easy-to-see poses per joint ("straight up", "level") give the exact line between servo
number and real angle. See [5. Kinematics §3](05-kinematics-explained.md#3-servo-number--real-angle).

## Calibrating the camera with the arm itself

No checkerboard, no ruler on the table: you steer the gripper around a block and the
arm's own forward kinematics says where it is. Errors in the lengths then mostly
**cancel**, because inverse kinematics undoes the same forward kinematics. A simulated
arm with ±3 mm length errors and ±2 servo-step pose errors still landed within about
4 mm (median). See [5. Kinematics §6](05-kinematics-explained.md#6-camera-pixel--table-millimetres-homography).

## Grab height that follows the reach

The data from the real calibration showed taught grab heights rising from 4 mm (near)
to 25 mm (far), correlation 0.96 — a small model error. One average height would have
pushed the gripper 14 mm into the table at the far edge. A straight-line fit over the
reach brought the error at the taught points to ≤ 4 mm. Found by looking at the numbers
before running the sorter, not by crashing.

## Wrist pitch and roll

Channel 4 (S/W) turns the gripper around its own axis (roll); channel 7 (J/L) tilts it
(pitch). The first kinematics configuration had them swapped — the calibration window
showed "wrist S/W", and the mistake was caught before the wrist poses were recorded. Now:

* `wrist` in the IK chain = **channel 7**;
* `wrist_roll` = **channel 4**, held at one value, never computed;
* `kinematics.missing()` refuses a configuration where two joints share a channel.

## Gripper straight down first

`ik()` tries the gripper pointing straight down first (−90°), then tilts up to −45° only
if needed to reach far points. A top-down grip is the most reliable for blocks, and the
fingers come down beside the block instead of pushing it.

## Waiting for a still object

`kin_sort.py` only picks an object that has stayed within 6 pixels for 12 frames, with
nothing else moving for 0.8 s and no hand in view for 1 s. A hand placing the block, or a
block still rolling, is not grabbed.

## Many blocks, one after another

The table is looked at again before **every** pick instead of making one list at the start:
a pick can nudge a neighbour, and you can add or move blocks at any time.

The open gripper is much wider than a block (about 250 pixels against 80), so it could push
a neighbour away. Its outline was measured in the 28 recorded picks, and a block is only
picked when no other block is inside that outline. The block with the most room goes first,
which also makes room for the others. Tested on 600 made-up tables of 2 to 8 recorded
blocks: with one and a half block widths between them all were sorted, closer ones only partly.

## Ignoring shadows, stopping for hands

The first sorter called everything "new" that differed from the empty table by more than
40. A person's shadow differs by more than that, so it became an object. The rules now use
what the pictures of 28 recorded picks (3,490 pictures checked) showed:

* a shadow changes the board's brightness but hardly its colour (below 0.1 on the scale in
  `compare()`), blocks and hands change its colour (above 0.3). The price: a white or grey
  object looks like a shadow and is not seen;
* a block must also have a colour of its own (`PAINT`). Once the learned table was wrong
  around a brick, so the white board there looked new, became one huge "object", and was
  never learned again. White board is now never an object, whatever was learned;
* skin has a medium colour strength; the orange arm is much stronger, a tan bowl weaker. The
  arm alone nearly always showed fewer than 1,800 skin-coloured pixels, a hand reaching in
  usually 5,000 to 30,000. (The first limit was too low: a tan bowl that had been lifted
  while the table was learned counted as a hand, and the arm waited for ever.)

A hand stops the arm in the **middle** of a move, so the pause is in the Uno: only the Uno
knows where on the path the servos are. The laptop just sends `!` and `~`.

This is a convenience, not a safety system. A camera can miss a gloved hand or a sleeve, and
it needs some tenths of a second. The switch of the power strip, which cuts both servo
supplies, is the emergency stop.

## Recording runs

The program cannot feel whether it holds the block: it prints `done: dropped in
'yellow'` even when the block fell during the lift (this happened — the camera showed
it). So `--record` saves pictures of every move. Most fixes on this page were found by
watching videos and camera pictures of real runs, not by guessing.

## Channel numbers

The servos are on channels 0, 1, 2, 4, 7, 8 simply because that is how this arm was
wired while testing. To use other channels, change them in **all** of these places:
`arm.py` (`CHANNELS`, `GRIPPER`), `arm_control.py` (`SERVO1`…`SERVO6`), `teach.py`
(`JOINTS`, `ARROWS`, `LETTERS`), `kin_calibrate.py` (`KEYS_FOR`), and `kinematics.json`
(`joints.*.ch`, `wrist_roll.ch`, `gripper.ch`). Easier: wire them like this build.

Next: [7. Troubleshooting →](07-troubleshooting.md)
