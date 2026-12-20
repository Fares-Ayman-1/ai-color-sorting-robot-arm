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
| Nothing moves at all, no error | power strip off, the series link or a rail wire is loose, or `V+` not connected | switch on; measure 5.5 to 6.0 V at the `V+`/`GND` screws. Much less means one supply is off, or the series link is wrong |
| `The arm did not move` | the camera did not see the arm come down: `SDA` and `SCL` swapped or loose (this happened here), or no power on `V+`. The Uno answers `moved` anyway: it can't see the servos | power strip **off** and USB out, fold the arm up to home by hand (it can jump later). Check `A4` → `SDA` and `A5` → `SCL`, then the rail wires, the series link and the `V+`/`GND` screws; measure 5.5 to 6.0 V |
| No reply / timeout, Uno seems frozen | loose I2C (`SDA`/`SCL`) or servo wire | check every wire, then reset the Uno |
| Servos shake, twitch, or "vibrate" when several move | supply voltage dips | a second 1000 µF capacitor beside the first (one is fitted here); thick short power wires straight to the screws instead of through the breadboard rail; `V+` should stay above ~4.7 V while moving |
| The breadboard rail or a power wire gets warm | more current than it is made for | switch off; run thick wires from the supplies [straight to the screws](01-parts-and-wiring.md#the-breadboard-rail-is-the-weak-point) |
| One servo hums and gets hot | pushed past its end, or the joint is blocked | set a narrower range with `limit`; check nothing blocks the joint |
| The arm jumps at full speed on the very first move | the PCA9685 lost power, so positions are unknown | normal after power-up — that is why programs go home first. Keep the PCA9685 powered between runs |
| Every program starts with a 2-second pause | opening the port resets the Uno; `Arm()` waits 2.2 s for it to boot | normal |
| A joint moves the wrong way for its key | servo mounted the other way round | fine for the kinematics (reference poses handle it); only the key direction feels odd |

## Camera and vision

| Symptom | Likely cause | Fix |
|---|---|---|
| `No picture from camera 0` | wrong number, or another app uses the camera (Windows Camera, WhatsApp, a browser…) | close other apps; try `0` and `1`; unplug and replug the webcam |
| The picture is the laptop camera, or grey with a lock icon | the camera numbers swapped after replugging | `kin_sort.py` finds the right camera by itself; for the other programs use the other number (`python kin_calibrate.py 1`) |
| `No camera sees the white table` | webcam unplugged or used by another app, the room is dark, or the table is not white | check those; for another table colour change `TABLE_WHITE` / `table_share()` in `detect.py` |
| The webcam disappears during a run | USB cable pulled or bent by the arm | route the cable away from the arm and tape it |
| `objects: 2` with one block | the empty table was learned wrongly, or the arm is in view | arm at home, empty table, press `b`; draw the work area with `r` in `detect.py` so bowls and arm are outside |
| A block's colour is wrong | lighting changed, or the colour is between two ranges | keep the light constant; hue ranges are in `detect.color_name()` |
| A blue or black block is "other" | by design: only red, green, yellow have their own bowl | — |
| A white or grey block is not seen at all | it looks like a shadow on the white board | use coloured blocks |
| `hand in view - waiting` but there is no hand | something skin-coloured is on the board (wood, cardboard, a beige block) | press `b`: that spot is learned as part of the table. If it comes back, take the thing away or raise `SKIN` in `detect.py` |
| The arm does not stop for a hand | glove or sleeve, or very different light or skin tone | pull the sleeve up; lower `SKIN` (for pale skin) or `HAND_PIXELS` in `detect.py`. Use the switch of the power strip in an emergency |
| It stays on `learning the empty table` | something keeps moving in the picture, or the light flickers | keep still for a second, steady the camera |
| `put blocks down` with a block clearly visible | the block is outside the work-area box, or smaller than `min_area` | move it inside; lower `min_area` with `-` in `detect.py` |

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
| It prints `done: dropped in 'red'` but the block is not in the bowl | the program cannot feel the block. It only checks that the arm moved, and then whether the block is still on the table | run with `--record` and look at `sheet.jpg` |
| With a hand in view the arm first finishes its move | older firmware on the Uno | upload `servo_control/servo_control.ino` again |
| `too close together - move them apart` | the open gripper would hit a neighbour | leave about one and a half block widths between blocks |
| `blocks touching - move them apart` | two blocks look like one patch, or one block is very big | separate them; for one big block raise `TWO_BLOCKS` in `detect.py` |
| `missed it 3 times - move the block` | the gripper closed beside the block 3 times | move the block a little; if it happens everywhere, redo the camera points |
| `interrupted before the grab: looking again` | a hand came in before the gripper closed | normal: it goes home and starts again |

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
