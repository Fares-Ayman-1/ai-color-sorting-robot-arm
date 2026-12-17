# 7. Troubleshooting

[← 6. Why it is written this way](06-why-it-is-written-this-way.md) · [Docs index](README.md)

Most of these really happened while building this robot. First rule: **when servos
misbehave, check the power and the wires before the code.**

## Arduino and servos

| Symptom | Likely cause | Fix |
|---|---|---|
| `Cannot open COM6` / `Access denied` / `PermissionError` | another program holds the port: the Arduino IDE (even just open), its Serial Monitor, or another Python script | close them; only one program can use COM6. Check with Task Manager for leftover `python.exe` |
| Upload fails with "port busy" | same as above | close the Serial Monitor and all scripts |
| Keys change the numbers in `arm_control.py` but nothing moves | a **different sketch** is on the Uno (an old test sketch answered `DONE` to `show`) | upload `servo_control/servo_control.ino` again; `show` must list `ch 0: …us now …` |
| `the Uno did not understand 'm …'` | old firmware without the `m` command | upload `servo_control.ino` again |
| Nothing moves at all, no error | servo power switch off, or `V+` not connected | switch on; measure 5 V at the `V+`/`GND` terminal |
| No reply / timeout, Uno seems frozen | loose I2C (`SDA`/`SCL`) or servo wire | check every wire, then reset the Uno |
| Servos shake, twitch, or "vibrate" when several move | supply voltage dips | capacitors across `V+`/`GND` (2 × 1000 µF here), thick short power wires; `V+` should stay above ~4.7 V while moving |
| One servo hums and gets hot | pushed past its end, or the joint is blocked | set a narrower range with `limit`; check nothing blocks the joint |
| The arm jumps at full speed on the very first move | the PCA9685 lost power, so positions are unknown | normal after power-up — that is why programs go home first. Keep the PCA9685 powered between runs |
| Every program starts with a 2-second pause | opening the port resets the Uno; `Arm()` waits 2.2 s for it to boot | normal |
| A joint moves the wrong way for its key | servo mounted the other way round | fine for the kinematics (reference poses handle it); only the key direction feels odd |

## Camera and vision

| Symptom | Likely cause | Fix |
|---|---|---|
| `No picture from camera 0` | wrong number, or another app uses the camera (Windows Camera, WhatsApp, a browser…) | close other apps; try `0` and `1`; unplug and replug the webcam |
| The picture is the laptop camera, or grey with a lock icon | the camera numbers swapped after replugging | use the other number (`python kin_sort.py 1`) |
| The webcam disappears during a run | USB cable pulled or bent by the arm | route the cable away from the arm and tape it |
| `objects: 2` with one block | background not learned, or a shadow / the arm in view | arm at home, empty table, press `b`; draw the work area with `r` in `detect.py` so bowls and arm are outside |
| A block's colour is wrong | lighting changed, or the colour is between two ranges | keep the light constant; hue ranges are in `detect.color_name()` |
| A white / grey / blue block is "other" | by design: only red, green, yellow have their own bowl | — |
| `waiting for one object` with a block clearly visible | the block is outside the work-area box, or smaller than `min_area` | move it inside; lower `min_area` with `-` in `detect.py` |

## Calibration and kinematics

| Symptom | Likely cause | Fix |
|---|---|---|
| `outside the calibrated area (dotted line)` | no camera points near there | add camera points in that area (`kin_calibrate.py`, SPACE + Enter) |
| `can't reach … out of reach` | too far from (or too close to) the base | move the object; the dotted area shows where it works |
| `… elbow too low` | reaching that point would put the elbow near the table | move the object nearer the middle |
| `… shoulder servo would need 197 (range 0..180)` | the joint cannot get there within its limits | move the object, or widen that servo's `limit` if it is safe |
| `channel mix-up` | two joints, or a joint and `wrist_roll`, on the same channel in `kinematics.json` | wrist = channel 7 (pitch), wrist_roll = channel 4 |
| The calibration window shows `wrist S/W` | wrist mapped to the roll servo | the wrist **pitch** is channel 7 (J/L); fix `kinematics.json` |
| `both poses have nearly the same servo number` | the two reference poses of a joint are less than 10 steps apart | redo one of them — they must be clearly different poses |
| Fit error of one camera point much bigger than the others | that point was taught badly (gripper not centred on the block) | delete it (`n` deletes the last one) and teach it again |
| Gripper misses to one side everywhere | the camera or the arm base moved | redo the camera points |
| Gripper goes too low (touches the table) or grabs too high | grab height off | teach camera points with the gripper exactly at grabbing height; check the "grab height follows reach" line in the panel |

## Picking and sorting

| Symptom | Likely cause | Fix |
|---|---|---|
| The block falls out during the lift | gripper not closed tightly enough, or it grabbed only the top of a tall block | `kin_calibrate.py` → close the gripper firmly on a block → `k`; use smaller / shorter blocks |
| A finger hits the block and knocks it over | the block is not where the camera thinks (calibration), or the block is tall | redo camera points near there; record with `--record` to see |
| The arm hits a bowl on the way | the bowl pose is too low, or a bowl moved | record that bowl pose again, higher and over the middle |
| It prints `done: dropped in 'red'` but the block is not in the bowl | the program cannot feel the block — it always says done | run with `--record` and look at `sheet.jpg` |
| It picks while I am still placing the block | — | it waits for 12 still frames; place the block and take your hand away |

## Getting help from the recordings

```powershell
python kin_sort.py 0 --record
```

Each pick saves `recordings/<time>_<colour>/`:

* `sheet.jpg` — one camera picture after each of the 14 moves, labelled
  ("down to object", "close gripper", "lift", …). Look for the first picture where
  something is wrong.
* `moves.txt` — the object's position in mm, the grab height, and every servo number
  sent, with times.
* `frames/` — every picture (about 12 per second).

The camera looks straight down, so it shows left/right/forward errors well but heights
poorly. For heights, watch from the side.
