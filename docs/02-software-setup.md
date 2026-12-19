# 2. Software setup

[← 1. Parts and wiring](01-parts-and-wiring.md) · [Docs index](README.md) · Next: [3. Build step by step →](03-build-step-by-step.md)

Everything runs on **Windows** (the keyboard tool `arm_control.py` uses the Windows-only
`msvcrt` module; the rest also works on Linux/macOS with another serial port name).

## 1. Python and the three libraries

1. Install **Python 3.10 or newer** from python.org (this build: 3.13.7).
   Tick *"Add python.exe to PATH"* in the installer.
2. Open PowerShell in the project folder and install the libraries:

```powershell
pip install -r requirements.txt
```

| Library | Used for |
|---|---|
| `pyserial` | talking to the Arduino over the USB cable (`COM6`) |
| `opencv-python` | webcam, image processing, the video windows, the camera→table mapping |
| `numpy` | arrays and maths used by OpenCV and the kinematics |

## 2. Arduino IDE (to put the firmware on the Uno)

1. Install the **Arduino IDE 2** from arduino.cc.
2. Plug in the Uno by USB. In Windows *Device Manager → Ports* it shows as
   `Arduino Uno (COMx)`. This build used **COM6**. If yours is different, change
   `PORT = "COM6"` at the top of [`arm.py`](../arm.py)
   (`arm_control.py` also accepts it as an argument: `python arm_control.py COM5`).
3. Open [`servo_control/servo_control.ino`](../servo_control/servo_control.ino) in the IDE,
   choose *Tools → Board → Arduino Uno* and the right *Port*, and press **Upload**.
   No extra libraries are needed: it only uses `Wire` and `EEPROM`, which come with the IDE.

Command-line alternative (the same tool the IDE uses inside):

```powershell
& "$env:LOCALAPPDATA\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" compile --fqbn arduino:avr:uno servo_control
```

```powershell
& "$env:LOCALAPPDATA\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" upload -p COM6 --fqbn arduino:avr:uno servo_control
```

> Only one program can use COM6 at a time. Close the IDE's **Serial Monitor** and every
> Python script before uploading, and close the Serial Monitor before running Python.

## 3. Talk to the firmware by hand (Serial Monitor)

Open *Tools → Serial Monitor*, set **9600 baud** and line ending **Newline**. After a
reset the Uno prints:

```
ready. type: <ch> <deg>   e.g. 1 90   (help: show)  ! pause ~ go
```

Commands you can type (Python sends exactly the same text):

| Command | Example | What it does | Reply |
|---|---|---|---|
| `<ch> <deg>` | `1 90` | move one servo to 0–180°, smoothly | `ch 1 -> 90 deg` (after it arrives) |
| `m <ch> <deg> ...` | `m 0 115 1 168 2 152` | move several servos **together**, eased start and stop, all arrive at once | `moved` |
| `!` and `~` | `!` | pause an `m` move (slows to a stop in 0.2 s) / go on with it | none |
| `pulse <ch> <us>` | `pulse 0 1500` | move to a raw pulse width in microseconds (400–2600) — used to find limits | `ch 0 pulse 1500` |
| `limit <ch> <min> <max>` | `limit 1 400 2600` | save that servo's safe pulse range in the Uno's EEPROM | `limits saved` |
| `show` | `show` | list every channel's limits and current pulse | `ch 0: 400..2600us now 1807` … |
| `speed <1-8>` | `speed 2` | slower (1) or faster (8); default 4; resets when the port is reopened | `speed 2` |
| `off <ch>` | `off 8` | stop sending a signal: the servo goes limp | `ok off` |

What "degrees" mean: `0` is the servo's saved **min** pulse, `180` is its saved **max**
pulse, and everything in between is a straight line. So `90` is always the middle of
the range you allowed — not necessarily "straight up". Real joint angles come later,
from calibration (see [5. Kinematics](05-kinematics-explained.md)).

## 4. Find each servo's safe range (limits)

A fresh Uno has no saved limits, so every channel is limited to **1000–2000 µs** (a safe
middle range). Most servos can do more. Find the real range **one servo at a time**:

1. Power on, open the Serial Monitor, and type `pulse 0 1500` (middle).
2. Go down in steps of 100: `pulse 0 1400`, `pulse 0 1300`, … Watch and **listen**.
   Stop when the joint reaches its mechanical end or the servo starts to hum or strain.
   Go back up 50–100 µs from there: that is `min`.
3. Do the same upward from 1500 to find `max`.
4. Save: `limit 0 <min> <max>`, then check with `show`.
5. Repeat for channels 1, 2, 4, 7 and 8.

Limits this build ended up with:

| Channel | Joint | min µs | max µs |
|---|---|---|---|
| 0 | base | 400 | 2600 |
| 1 | shoulder | 400 | 2600 |
| 2 | elbow | 400 | 2600 |
| 4 | gripper roll | 400 | 2600 |
| 7 | wrist pitch | 500 | 2600 |
| 8 | gripper | 1160 | 2200 |

Do not copy these blindly — a servo pushed past its end stalls, gets hot, and drags the
supply voltage down for all the others. The gripper especially: its range is only the
part where the fingers actually move.

## 5. Check the Python side

Close the Serial Monitor, then:

```powershell
python arm.py set 1 90
```

The shoulder should move to the middle of its range and the program prints `done`.
If it says `Cannot open COM6`, something else still holds the port.

Next: [3. Build step by step →](03-build-step-by-step.md)
