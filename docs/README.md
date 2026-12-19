# Documentation

How to build this colour-sorting robot arm **from scratch**, how every part of the code
works, and why it is written the way it is.

| # | Page | Read it when… |
|---|---|---|
| 1 | [Parts and wiring](01-parts-and-wiring.md) | you are buying parts and connecting them (read the safety rules!) |
| 2 | [Software setup](02-software-setup.md) | installing Python, uploading the Arduino firmware, setting servo limits |
| 3 | [Build it step by step](03-build-step-by-step.md) | **start here to build one** — 12 steps, each with a check |
| 4 | [How the code works](04-how-the-code-works.md) | you want to understand or change a file |
| 5 | [Kinematics explained](05-kinematics-explained.md) | you want the maths: forward/inverse kinematics, camera mapping |
| 6 | [Why it is written this way](06-why-it-is-written-this-way.md) | the design decisions and the real problems behind them |
| 7 | [Troubleshooting](07-troubleshooting.md) | something does not work |

**Interactive explainer:** live at <https://robot-arm-explainer.vercel.app>
(source: [`explainer.html`](explainer.html)). Click the board to place a block and watch the simulated arm compute its angles
and run the whole pick, using this arm's real calibration.

**3D wiring page:** live at <https://robot-arm-explainer.vercel.app/wiring-3d.html>
(source: [`wiring-3d.html`](wiring-3d.html)). Watch every wire being connected, then connect
them yourself: a wrong wire is refused and explained.

## In one minute

* A **USB webcam** looks down at a white table and finds a block and its colour
  ([`detect.py`](../detect.py)).
* The block's pixel is turned into **millimetres on the table**, and **inverse
  kinematics** computes the servo angles to reach it ([`kinematics.py`](../kinematics.py)).
* The laptop sends the moves as text over USB to an **Arduino Uno**
  ([`arm.py`](../arm.py)), which drives six servos smoothly through a **PCA9685** board
  ([`servo_control.ino`](../servo_control/servo_control.ino)).
* The arm picks the block, lifts it, carries it over the top
  ([`sort.py`](../sort.py)) and drops it in the bowl for its colour
  ([`kin_sort.py`](../kin_sort.py)).
* Everything measured — arm lengths, joint poses, camera points, bowl poses — is
  calibrated once with [`kin_calibrate.py`](../kin_calibrate.py) and
  [`arm_control.py`](../arm_control.py) and stored in JSON files.
