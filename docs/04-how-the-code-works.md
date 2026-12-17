# 4. How the code works

[← 3. Build step by step](03-build-step-by-step.md) · [Docs index](README.md) · Next: [5. Kinematics explained →](05-kinematics-explained.md)

This page walks through every file: what it does, the important functions, and how the
files call each other. The maths of the arm has its own page:
[5. Kinematics explained](05-kinematics-explained.md).

## The big picture

```mermaid
flowchart LR
    CAM[USB webcam] --> DET[detect.py<br/>find object + colour]
    DET --> SORT[kin_sort.py<br/>main program]
    SORT --> KIN[kinematics.py<br/>pixel → mm → servo angles]
    KIN --> SORT
    SORT --> PATH[sort.py<br/>safe carry path]
    PATH --> ARM[arm.py<br/>serial link]
    SORT --> ARM
    ARM -- "USB serial: m 0 108 1 83 ..." --> FW[servo_control.ino<br/>on the Uno]
    FW -- I2C --> PCA[PCA9685] --> SERVOS[6 servos]
    KJ[(kinematics.json)] --> KIN
    PJ[(poses.json)] --> SORT
    VJ[(vision.json)] --> DET
```

| Layer | File | One job |
|---|---|---|
| firmware | `servo_control/servo_control.ino` | turn text commands into smooth servo motion |
| hardware link | `arm.py` | opens the serial port and sends moves, waiting for each one to finish (the keyboard tools talk to the port directly, so their video / keys never freeze, see below) |
| motion rule | `sort.py` | how to carry something from A to B without hitting the bowls |
| eyes | `detect.py` | find objects and name their colour |
| brain | `kinematics.py` | geometry: camera pixel → table mm → joint angles → servo numbers |
| programs | `kin_sort.py`, `kin_calibrate.py`, `arm_control.py` | what you actually run |
| data | `kinematics.json`, `poses.json`, `vision.json` | everything measured or taught, kept out of the code |

## One pick, start to finish

What happens after you press `g` in `kin_sort.py`:

```mermaid
sequenceDiagram
    participant K as kin_sort.py
    participant D as detect.py
    participant M as kinematics.py
    participant S as sort.py
    participant A as arm.py → Uno
    K->>D: detect(frame) → yellow at pixel (278, 230)
    K->>M: targets_for_pixel((278, 230))
    M-->>K: above: base 108, shoulder 97, elbow 117, wrist 34<br/>grasp: base 108, shoulder 83, elbow 126, wrist 55
    K->>A: open gripper
    K->>S: carry_joints(home → above)
    S->>A: shoulder up · turn + reach · shoulder down
    K->>A: move to grasp (straight down)
    K->>A: close gripper, wait 0.3 s
    K->>A: back to above (lift)
    K->>S: carry(to the "yellow" bowl pose)
    K->>A: open gripper, wait 0.3 s
    K->>S: carry(to "home")
```

---

## `servo_control/servo_control.ino` — the Arduino firmware

### Talking to the PCA9685

The PCA9685 is controlled over I2C by writing to its registers:

* `setup()` puts the chip to sleep (`MODE1 = 0x10`), sets the **prescale** register
  `0xFE` to `121`, and wakes it with auto-increment (`MODE1 = 0x20`).
  The PWM frequency is `25 MHz / (4096 × (121 + 1)) ≈ 50.03 Hz` — one pulse every
  20 ms, which is what hobby servos expect.
* Each channel has 4 registers starting at `0x06 + 4 × channel`: ON time (2 bytes)
  and OFF time (2 bytes), in ticks of 1/4096 of the 20 ms period.
* `rawPulse(c, us)` turns microseconds into ticks — `ticks = us × 4096 / 20000`
  (rounded), so 1500 µs → 307 ticks — and writes ON = 0, OFF = ticks.
* `chOff(c)` sets the "full off" bit: no pulses, the servo goes limp.

### Limits and degrees

* `cal[16]` holds each channel's `{min, max}` pulse in µs. It is stored in the Uno's
  **EEPROM** (byte 0 = marker `0xA5`, then the array), so it survives power-off and
  every program sees the same limits. No marker → safe default 1000–2000 µs.
* A command in degrees is converted with `map(deg, 0, 180, min, max)`.
  The Python side never has to know about microseconds.

### Two kinds of smooth motion

* `moveTo(c, us)` — one servo. Steps `stepUs` µs (default 4) every 8 ms:
  about 500 µs per second. Constant speed.
* `moveMany(n, ch[], to[])` — several servos together (the `m` command). The time is
  set by the **biggest** move: `T = biggest change (µs) × 10 / stepUs` ms
  (2.5 ms per µs at the default speed, at least 250 ms). Every 10 ms all servos are set to

  ```
  p = 0.5 − 0.5 · cos(π · t / T)        // goes 0 → 1, slowly at both ends
  pulse = from + (to − from) · p
  ```

  This "cosine ease" means the arm starts gently, speeds up, and stops gently, and
  every joint arrives at the same moment — so the gripper moves along one smooth path
  instead of one joint after another.

### Remembering where the arm is after a reset

Opening the serial port **resets the Uno** (every time a Python program starts). The
old firmware then forgot all positions, and the first move made the servo jump at full
speed. The PCA9685 has its own power and keeps sending pulses while the Uno restarts,
so the new `setup()` checks: if the chip is already running at prescale 121, it does
**not** re-initialise it; it reads each channel's ON/OFF registers back
(`readPulse()`) and stores them in `cur[]`. The next move starts from where the arm
really is. If a channel's position is unknown (`cur = 0`, e.g. after power-up), the
first move to it is a direct jump — that is why the programs go to `home` first.

### The command parser (`loop()`)

Reads one line, splits it at the first space, and dispatches on the first word
(`show`, `off`, `limit`, `pulse`, `m`, `speed`, or a channel number). Every command
answers with exactly one line **after** the motion has finished, so the PC knows when
the arm has arrived. Unknown input gets `? e.g. 1 90`.

---

## `arm.py` — the serial link

| Name | What it does |
|---|---|
| `PORT = "COM6"` | the Uno's serial port — change it here if yours differs |
| `CHANNELS = [0, 1, 2, 4, 7, 8]`, `GRIPPER = 8` | the servos this arm has |
| `load_poses()` / `save_poses()` | read / write `poses.json` (next to the script) |
| `Arm()` | opens the port, **waits 2.2 s** (the Uno resets and boots), clears old input |
| `Arm.move(ch, deg)` | sends `"<ch> <deg>"`, waits for the `ch …` reply |
| `Arm.move_many({ch: deg})` | sends `"m ch deg ch deg …"`, waits for `moved`; raises a clear error if the Uno answers `?` (old firmware) |
| `Arm.go(name)` | moves to a saved pose with one `move_many` |

`Arm` is a context manager (`with Arm() as arm:`) so the port is always closed, even
after an error. It also has a tiny command line: `python arm.py list`, `go home`,
`set 1 90`.

## `sort.py` — the safe carry path

`carry_joints(arm, home, target)` moves the arm to any target in **three** smooth moves:

1. **shoulder up** to its `home` value (the arm lifts),
2. **turn + reach**: base, elbow, wrist and roll together, while the arm is high,
3. **shoulder down** to the target value — the gripper comes down from above.

`carry(arm, poses, name)` does the same for a saved pose name. This order exists because
of two real crashes, see [why](06-why-it-is-written-this-way.md#the-carry-path).
`sort.py` also still contains the first version of the sorter (`sort_object`, fixed
pick spot, `python sort.py red green`), which uses the `pick_above` / `pick` poses.

## `detect.py` — finding objects

`detect(frame, roi, background, min_area)`:

1. **Crop** to the work-area box (`roi` from `vision.json`) so the bowls, the arm and the
   room are ignored.
2. **Blur** a little (5×5 Gaussian) to remove camera noise.
3. **Make a mask** of "object" pixels:
   * with a learned `background` (an image of the empty table): pixels whose colour
     differs from the background by more than 40 in any channel — finds **any** object;
   * without one: any strongly coloured pixel (HSV saturation > 90, value > 60).
4. **Clean** the mask (morphological open, then close) and find the outer **contours**.
5. Skip contours smaller than `min_area` (800 px²). For each object: centre (image
   moments), bounding box, area, and its colour from `color_name()`.

`color_name(hsv_pixels)` works in **HSV** (hue, saturation, value). OpenCV's hue goes
0–179. A pixel counts as coloured if saturation > 80 and value > 50; if fewer than 40 %
of the object's pixels are coloured it is white/black/grey → `other`. Otherwise the
hues vote:

| Colour | Hue range (0–179) |
|---|---|
| red | below 9 or 168 and above |
| yellow | 18 – 35 |
| green | 36 – 89 |

The winner needs more than 50 % of the votes, else `other` (blue, purple, mixed…).

`open_camera(index)` tries the DirectShow backend first, then Media Foundation, and
only accepts a camera that really delivers a frame. Run `python detect.py 0` on its own
to test the camera, draw the work area with `r`, and adjust `min_area` with `+`/`-`.

## `kinematics.py` — the geometry

All the maths is explained step by step in [5. Kinematics explained](05-kinematics-explained.md).
The functions:

| Function | In → out |
|---|---|
| `load()` / `save()` | `kinematics.json` ↔ a Python dict (missing keys filled from `DEFAULT`) |
| `missing(cfg)` | list of calibration steps still to do (empty = ready); also catches two joints on one channel |
| `servo_to_joint()` / `joint_to_servo()` | servo number ↔ real joint angle, from two reference poses |
| `fk_angles()` / `fk()` | joint angles (or servo numbers) → gripper position (x, y, z) mm |
| `ik_angles()` | gripper position + tilt → joint angles (or `None` if out of reach) |
| `ik()` | gripper position → servo numbers, trying tilts from straight down (−90°) to −45° |
| `fit_camera()` | ≥ 4 (pixel, x y z) pairs → homography `H` (pixel → table mm) |
| `fit_grasp_height()` / `grasp_z_at()` | grab height as a straight line over reach |
| `pixel_to_xy()`, `inside_area()` | camera pixel → mm; is it inside the calibrated area? |
| `targets_for_pixel()` | pixel → (above pose, grasp pose) or a reason why not |

`python kinematics.py` runs a self-test with a made-up arm (no hardware).

## `kin_calibrate.py` — the calibration tool

One window: the camera picture on the left, a checklist on the right. You move the arm
with the same keys as `arm_control.py` and press a key to save what you see.

* **Lengths** are typed in the terminal the first time (or with `--lengths`).
* **Keys 1–8** save a reference pose (servo number ↔ known joint angle). It refuses two
  poses of one joint that are less than 10 servo steps apart (a typo, not a real pose).
* **`b` / `SPACE` / `Enter`** save a camera point: the object's pixel plus all servo
  numbers while the gripper is around it. Every save calls `refit()`, which recomputes
  each point's x y z with forward kinematics and fits the camera again, so the panel
  always shows the current fit error.
* **`o` / `k`** save the gripper open / closed numbers.
* **`t` / `y`** test: go above the detected object, then down onto it.

Arm motion here goes through `Mover` from `teach.py` (below), so the video never freezes.
Multi-step moves (go home, go above) are queued as **stages**: each stage starts only
when the previous one has finished — the same shoulder-up / turn / shoulder-down order
as `sort.py`.

## `kin_sort.py` — the sorter (main program)

**Main loop**, about 25 times a second:

1. Read a frame, `detect()` objects inside the work area.
2. Exactly **one** object? Check it is inside the calibrated area and has stayed within
   6 pixels for **12 frames** (so a hand still placing it is not grabbed).
3. Ask `kinematics.targets_for_pixel()` for the above and grasp poses. If it can't
   reach, the reason is written on the screen.
4. On `g` (or immediately with `--auto`) run `cycle()` — the pick shown in the sequence
   diagram above.
5. Throw away 15 stale frames (the camera buffered them while the arm moved).

**`cycle()`** returns the bowl name. Colours `red`, `green`, `yellow` go to their bowl;
anything else goes to `other`.

**`--record`** wraps the arm in a `Recorder`: a background thread saves every second
camera frame while the arm moves, every `move_many` is logged with its step name and
time, and at the end it writes `recordings/<time>_<colour>/`:
`sheet.jpg` (one picture after each move), `moves.txt` (what was sent) and `frames/`.
The program cannot feel whether it holds the block — it always prints `done` — so the
recording is how you check what really happened.

## `arm_control.py` — keyboard control and pose recording

Reads keys with Windows `msvcrt` (no window needed). Each key changes a target angle;
the loop sends **one** command at a time and waits for the Uno's reply before sending
the next, always sending the newest target — so holding a key never floods the Uno.
`P` saves all six angles as a named pose in `poses.json`; `--record home red green
yellow other` asks for those names in order. `1`–`9`, `H` and `G` go to saved poses.

## `teach.py` — helpers used by the calibration tool

`kin_calibrate.py` imports three things from it:

* `ARROWS` / `LETTERS` — the key → (channel, direction) map, the same keys as `arm_control.py`.
* `Mover` — **non-blocking** arm control for programs with a video window: `set()` queues
  a target, `tick()` (called every frame) sends the next command only when the Uno has
  answered the previous one. The video keeps running while the arm moves.

The rest of `teach.py` is an older, simpler alternative to kinematics: you teach ~9
spots by hand and it interpolates between them (thin-plate spline). It is kept because
`Mover` lives there; it is not needed for sorting.

---

## The data files

All three are plain JSON next to the scripts, so you can read and edit them.

**`poses.json`** — saved poses, servo numbers per channel (written by `arm_control.py`):

```json
"home":   {"0": 115, "1": 168, "2": 152, "4": 180, "7": 91, "8": 149},
"yellow": {"0": 150, "1": 125, "2": 152, "4": 180, "7": 91, "8": 149}
```

`kin_sort.py` needs `home`, `red`, `green`, `yellow`, `other`.

**`vision.json`** — work-area box `[x, y, width, height]` in pixels and the smallest
object area (written by `detect.py`):

```json
{"roi": [111, 7, 377, 473], "min_area": 800}
```

**`kinematics.json`** — everything calibrated (written by `kin_calibrate.py`):

| Key | Content |
|---|---|
| `lengths` | the five measured lengths in mm |
| `joints` | for base, shoulder, elbow, wrist: channel + two `[servo, real angle]` reference pairs |
| `wrist_roll` | channel 4, held at a fixed servo number (180) during every computed move |
| `gripper` | channel 8 and the `open` / `closed` servo numbers |
| `camera` | camera number, the camera points (pixel + servos + x y z), homography `H`, median grab height |
| `above_mm` | how high above the object to stop before going down (60 mm) |
| `pitches` | gripper tilts to try, best first (−90° = straight down … −45°) |

Next: [5. Kinematics explained →](05-kinematics-explained.md)
