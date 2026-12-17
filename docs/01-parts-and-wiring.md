# 1. Parts and wiring

[← Docs index](README.md) · Next: [2. Software setup →](02-software-setup.md)

This page lists everything the robot is made of and how to connect it. Read the
**safety** part before you plug in the power supply.

## Parts list

| Part | What this build used | Why it is needed |
|---|---|---|
| Robot arm kit | 6-servo desktop arm kit (the listing said 3× MG995 + 3× MG90S servos) | base, shoulder, elbow, wrist pitch, gripper roll, gripper |
| Microcontroller | **Arduino Uno** (genuine) + USB cable | receives commands from the PC and drives the servo board |
| Servo driver | **PCA9685** 16-channel PWM board (Adafruit-style, I2C address `0x40`) | makes 16 stable servo signals; the Uno alone cannot power or time six servos well |
| Servo power supply | **5 V DC, 10 A** enclosed switching supply | servos need a lot of current; never power them from the Uno |
| Capacitors | **2 × 1000 µF, 16 V** electrolytic | stop the servos shaking when the voltage dips (see below) |
| Power switch | any switch rated for the supply current, in the servo `+` wire | **your emergency stop** — a software stop is not enough |
| Camera | USB webcam | looks straight down at the table |
| Camera stand | a wooden post / arm above the table | holds the camera still; if it moves, calibration is lost |
| Table surface | a flat **white** board | plain background makes objects easy to find |
| Bins | 4 bowls (this build: 2 clear glass, 2 blue) | red, green, yellow, other |
| Objects | small coloured blocks / sponges (about 3–4 cm) | things to sort |
| Computer | Windows laptop or PC | runs the Python programs (vision + kinematics) |
| Wires | jumper wires (female–male), screw-terminal wires | connections |
| Tools | ruler (mm), screwdriver, multimeter (recommended), tape | measuring and checking |

> No Raspberry Pi is needed: the laptop does the thinking, the Uno only moves servos.

## How the parts talk to each other

```
 ┌───────────────┐  USB (serial 9600 baud)  ┌─────────────┐  I2C (SDA/SCL)  ┌──────────────┐   signal   ┌──────────┐
 │ Laptop        │ ───────────────────────► │ Arduino Uno │ ──────────────► │ PCA9685      │ ─────────► │ 6 servos │
 │ Python + OpenCV│ ◄─────────────────────── │ servo_control│                │ servo board  │            └──────────┘
 └───────┬───────┘   "moved" / "ch 1 -> 90"  └─────────────┘                 └──────┬───────┘                ▲
         │ USB                                                                      │ V+ / GND               │ power
 ┌───────┴───────┐                                                          ┌──────┴───────┐                │
 │ USB webcam    │  (looks down at the table)                               │ 5 V 10 A PSU │ ───────────────┘
 └───────────────┘                                                          └──────────────┘
```

## Wiring: Uno ↔ PCA9685 (logic side)

| Arduino Uno pin | PCA9685 pin | Meaning |
|---|---|---|
| `5V` | `VCC` | power for the PCA9685 **chip only** (logic) |
| `GND` | `GND` | common ground |
| `A4` | `SDA` | I2C data |
| `A5` | `SCL` | I2C clock |
| — | `OE` | leave unconnected (outputs enabled) |

## Wiring: power supply ↔ PCA9685 (servo side)

| Power supply | PCA9685 screw terminal |
|---|---|
| `+V` (5 V) → **through the power switch** → | `V+` |
| `−V` / `COM` | `GND` |

Then the two capacitors, **in parallel**, across the same screw terminal:

* long leg (`+`) → `V+`
* short leg / stripe (`−`) → `GND`

Getting the polarity wrong can make an electrolytic capacitor burst. Check twice.

### Why the capacitors?

With one servo everything was smooth. With three or more servos, they started to
shake and twitch. The cause was the supply voltage dipping for a moment when servos
start moving. One 1000 µF capacitor fixed it for two servos; with more servos the
shaking came back and a **second 1000 µF in parallel** (2000 µF total) fixed it.
If you add servos later and shaking returns, add more capacitance, and measure `V+`
with a multimeter while the arm moves — it should stay above about **4.7 V**.

## Servo channels

Plug each servo into the PCA9685 header with the **same channel number as this table**.
The code uses these numbers everywhere (see [why](06-why-it-is-written-this-way.md#channel-numbers)).

| Channel | Joint | What it does | Keyboard keys |
|---|---|---|---|
| **0** | base | turns the whole arm left / right | ← / → |
| **1** | shoulder | raises / lowers the upper arm | ↑ / ↓ |
| **2** | elbow | bends the forearm | A / D |
| **4** | gripper roll | turns the gripper around its own axis (like turning your palm) | S / W |
| **7** | wrist pitch | tilts the gripper up / down | J / L |
| **8** | gripper | opens / closes the fingers | Z / X |

Servo plugs have three wires. On the PCA9685 header the rows are labelled
`PWM` (signal), `V+` and `GND`. Match them:

| Servo wire colour (usual) | PCA9685 row |
|---|---|
| orange / yellow / white | `PWM` |
| red | `V+` |
| brown / black | `GND` |

## Safety rules

1. **Never** power the servos from the Uno's `5V` pin, and never connect the supply's
   `+` to the Uno's `5V`. Grounds are shared through the PCA9685 board — that is enough.
2. The supply has **mains voltage on its screw terminals** (L, N, earth). Cover them and
   unplug it before touching anything.
3. Keep the **servo power switch** within reach every time the arm moves. Switching it
   off stops the arm instantly; the Uno and the laptop keep running.
4. Before the first power-on, check with a multimeter that the supply really gives 5 V.
5. Keep cables (especially the webcam USB cable) **out of the arm's reach**. In this
   build the arm once dragged the webcam cable, and the webcam dropped off USB.
6. A loose servo or I2C wire can make the Uno hang. If nothing answers, check wires first.

## The table layout

```
            camera on a stand, looking straight DOWN
                           │
   ┌───────────────────────▼───────────────────────────┐
   │  (bowl)                                   (bowl)  │
   │                                                   │
 ══╡ ARM BASE        pick area (white board)           │
   │                                                   │
   │  (bowl)                                   (bowl)  │
   └───────────────────────────────────────────────────┘
```

* The camera must see the whole pick area. Use `python detect.py 0` to check
  (see [step 8 of the build](03-build-step-by-step.md#step-8--camera-and-work-area)).
* Put the bowls where the arm can reach them **from above**.
* When the arm is in its `home` pose it should be **out of the camera's view** of the
  pick area — the program learns the empty table while the arm is at home.
* Tape the board, the bowls, the arm base and the camera stand down. If any of them
  moves after calibration, the arm will miss.
