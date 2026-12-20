# AI colour-sorting robot arm

A webcam looks down at the table, finds an object and its colour, inverse kinematics
works out the servo angles, and the arm picks the object up and drops it in the bowl
for its colour (red, green, yellow, everything else = other).

Hardware: Arduino Uno on COM6 + PCA9685 servo board (I2C 0x40) + two supplies in series
(2.5 V 20 A + 3.6 V 10 A, about 6.1 V) through a breadboard power rail with one 1000 µF capacitor,
servos on channels 0 base, 1 shoulder, 2 elbow, 4 gripper roll, 7 wrist pitch, 8 gripper.
USB webcam (camera number 0; try 1 if the picture is the laptop camera).

## Documentation

**Want to build one?** Start with [docs/03 — Build it step by step](docs/03-build-step-by-step.md).
All guides are in [`docs/`](docs/README.md):

1. [Parts and wiring](docs/01-parts-and-wiring.md)
2. [Software setup](docs/02-software-setup.md) (`pip install -r requirements.txt`, firmware, servo limits)
3. [Build it step by step](docs/03-build-step-by-step.md)
4. [How the code works](docs/04-how-the-code-works.md)
5. [Kinematics explained](docs/05-kinematics-explained.md)
6. [Why it is written this way](docs/06-why-it-is-written-this-way.md)
7. [Troubleshooting](docs/07-troubleshooting.md)

## Sort

```powershell
python kin_sort.py
```

It runs by itself: it finds the camera that sees the white table, learns the table, then sorts every block you put down, one at a time.

* **Hand in view:** the arm stops and goes on 1 second after the hand is gone. If there is
  no hand, press `b`: it learns that spot as part of the table.
* **Many blocks:** put down several at once, about one and a half block widths apart. It sorts
  them one after another; a white ring shows the next one.
* **Shadows** are ignored (so white and grey objects are not seen).
* Keys in the video window: `p` pause / go on, `b` learn the empty table again, `q` quit.
* `--manual` waits for `g` before every pick; `--record` saves webcam pictures of every
  pick in `recordings\`.

The camera can miss a hand (a glove, a long sleeve), so keep the switch of the power strip
in reach: it turns both servo supplies off and is the emergency stop.

### With buttons instead of keys

```powershell
python gui.py
```

This opens a control panel in your browser: live picture, start, **STOP** (also the Space key), a count
for every bowl, and sliders to move each servo by hand (locked while sorting is on: press **Finish sorting** first). It sorts with the same code as `kin_sort.py`.
Close `kin_sort.py` first: only one program can use the camera and the arm.

* After you press **Connect**, the arm counts down 3 seconds and goes to `home`: keep clear. If the power was
  off before, it goes there in quick jumps, so fold it near `home` by hand first.
* If you close the page while the arm works, the arm stops.
* `python gui.py --demo` shows the same panel with a drawn table and arm: no camera, no Arduino.

## Files

| File | Job |
|---|---|
| `kin_sort.py` | main program: camera window, waits for one still object, runs the pick, stops for hands |
| `gui.py`, `gui.html` | control panel in the browser: the program and its page |
| `gui_demo.py` | the drawn table, camera and arm for `python gui.py --demo` |
| `detect.py` | opens the webcam, finds the object (not its shadow) and hands, names the colour |
| `kinematics.py` | pixel -> mm on the table, grab height, inverse kinematics -> servo angles |
| `sort.py` | safe carry path: shoulder up, turn, shoulder down onto the bowl |
| `arm.py` | talks to the Uno over COM6 (`m` = move several servos together) |
| `servo_control/servo_control.ino` | on the Uno: smooth moves through the PCA9685 |
| `kinematics.json` | calibration: lengths, joint poses, camera points, gripper |
| `poses.json` | `home` and the bowls `red`, `green`, `yellow`, `other` |
| `vision.json` | the work-area box the camera looks inside |

Setup tools (only to redo the data files):

| File | Job |
|---|---|
| `kin_calibrate.py` | makes `kinematics.json` step by step (`python kin_calibrate.py 0`) |
| `arm_control.py` | keyboard control; records `home` and bowl poses into `poses.json` |
| `teach.py` | keyboard + arm helpers used by `kin_calibrate.py` |

## Upload the Arduino code (only if the Uno was re-flashed with something else)

Close every Python script first (they hold COM6), then:

```powershell
& "$env:LOCALAPPDATA\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" upload -p COM6 --fqbn arduino:avr:uno servo_control
```

(compile first with `compile --fqbn arduino:avr:uno servo_control` if it says it needs to).
