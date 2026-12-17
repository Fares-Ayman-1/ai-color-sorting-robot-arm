# AI colour-sorting robot arm

A webcam looks down at the table, finds an object and its colour, inverse kinematics
works out the servo angles, and the arm picks the object up and drops it in the bowl
for its colour (red, green, yellow, everything else = other).

Hardware: Arduino Uno on COM6 + PCA9685 servo board (I2C 0x40) + 5 V 10 A supply,
servos on channels 0 base, 1 shoulder, 2 elbow, 4 gripper roll, 7 wrist pitch, 8 gripper.
USB webcam (camera number 0; try 1 if the picture is the laptop camera).

## Sort

```powershell
python kin_sort.py 0
```

In the video window: `b` with the table empty (arm at home), put one object down, `g` to
pick it. `--auto` picks without `g`; `--record` saves webcam pictures of every pick in
`recordings\`. `q` quits. Keep a hand on the servo power switch.

## Files

| File | Job |
|---|---|
| `kin_sort.py` | main program: camera window, waits for one still object, runs the pick |
| `detect.py` | opens the webcam, finds the object, names its colour |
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
