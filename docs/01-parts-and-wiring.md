# 1. Parts and wiring

[← Docs index](README.md) · Next: [2. Software setup →](02-software-setup.md)

This page lists everything the robot is made of and how to connect it. Read the
**safety** part before you plug in the power supplies.

Prefer to see it? The [3D wiring page](https://robot-arm-explainer.vercel.app/wiring-3d.html)
shows every wire and lets you practise connecting them.

## Parts list

| Part | What this build used | Why it is needed |
|---|---|---|
| Robot arm kit | 6-servo desktop arm kit (the listing said 3× MG995 + 3× MG90S servos) | base, shoulder, elbow, wrist pitch, gripper roll, gripper |
| Microcontroller | **Arduino Uno** (genuine) + USB cable | receives commands from the PC and drives the servo board |
| Servo driver | **PCA9685** 16-channel PWM board (Adafruit-style, I2C address `0x40`) | makes 16 stable servo signals; the Uno alone cannot power or time six servos well |
| Servo power supplies | **two** enclosed switching supplies **in series**: 2.5 V 20 A and 3.6 V 10 A (together about 6.1 V, at most 10 A) | servos need a lot of current; never power them from the Uno |
| Power rail | one breadboard power rail (a `+` row and a `−` row) | joins the supplies, the capacitor and the servo board — read [its limit](#the-breadboard-rail-is-the-weak-point) |
| Capacitor | **1 × 1000 µF, 16 V** electrolytic (keep a second one ready) | stops the servos shaking when the voltage dips (see below) |
| Power strip with a switch | both supplies plugged into the same strip | **your emergency stop** — a software stop is not enough |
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
 │ USB webcam    │  (looks down at the table)                               │ 2 supplies   │ ───────────────┘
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

If `SDA` and `SCL` are swapped, the lights are on and there is no error, but the arm does not move.

## Wiring: power supplies ↔ PCA9685 (servo side)

```
 supply 2 (2.5 V)          supply 1 (3.6 V)
   −V      +V ───────────── −V      +V
   │          series link            │
   │                                 │
   ▼                                 ▼
 − row ═══════ breadboard rail ═══ + row
   │        ├─ − 1000 µF + ─┤        │
   ▼                                 ▼
  GND  ───── PCA9685 screws ─────   V+
```

| From | To | Meaning |
|---|---|---|
| supply 2 `+V` | supply 1 `−V` | the **series link**: the two voltages add up |
| supply 2 `−V` | rail `−` row | 0 V, the common ground |
| supply 1 `+V` | rail `+` row | about 6.1 V |
| rail `−` row | PCA9685 screw `GND` | servo ground |
| rail `+` row | PCA9685 screw `V+` | servo power |
| capacitor short leg / stripe (`−`) | rail `−` row | |
| capacitor long leg (`+`) | rail `+` row | |

Getting the capacitor the wrong way round can make it burst. Check twice.

### Two supplies in series

* **The voltages add up:** 2.5 V + 3.6 V = **6.1 V**. Small servos (MG90S) are made for 4.8 to
  6 V, so this is slightly high. **Measure it with the servos unplugged**; if a supply has an
  adjusting screw, turn it down until you read **5.5 to 6.0 V**.
* **The currents do not add up.** The same current flows through both supplies, so the smaller
  one decides: at most **10 A**.
* **Both outputs must be isolated from mains earth.** With everything unplugged, a multimeter
  must show no connection between `−V` and the earth screw on either supply. If one is
  connected, do not put them in series.
* **Switch them on and off together,** from one power strip. If one can be off while the other
  is on, put a diode across each output (stripe to `+V`, rated above 10 A) unless the data
  sheet says it is built in.
* Never connect the two `+V` together, or the two `−V` together (that is parallel, and only
  for supplies made for it).

### The breadboard rail is the weak point

Breadboards are usually rated for only about
[2 A](https://www.jameco.com/z/BB400-Busboard-Prototype-Systems-400-Point-Solderless-Plug-in-Breadboard-with-4-Power-Rails_2284607.html)
to [3 A](https://cdn.shopify.com/s/files/1/1509/1638/files/AZ368_1660Breadboard.pdf), and six
servos can pull more when several move together. The rail and thin jumper wires can then get
hot and melt, and the voltage drops on the way.

* After a minute of moving, switch the power off and feel the rail and the wires. If they are
  warm, do not go on like this.
* **Better, if you build this new:** thick wires from the supplies straight to the `V+` and
  `GND` screws. Keep only the capacitor in the rail, and join the rail to the same two screws.

### Why the capacitor?

With one servo everything was smooth. With three or more servos, they started to
shake and twitch. The cause was the supply voltage dipping for a moment when servos
start moving. One 1000 µF capacitor fixed it for two servos; with more servos the
shaking came back and a second one in parallel (2000 µF total) fixed it. That was with a
5 V supply.

The build now has **one** capacitor. If the arm shakes, put the second one back in the same
two rows, and measure `V+` at the screws while the arm moves — it should stay above about
**4.7 V**.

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

1. **Never** power the servos from the Uno's `5V` pin, and never connect the rail's
   `+` row to the Uno's `5V`. Grounds are shared through the PCA9685 board — that is enough.
2. Both supplies have **mains voltage on their screw terminals** (L, N, earth). Cover them and
   unplug the power strip before touching anything.
3. There is no switch in the servo wire, so the **switch of the power strip** is the emergency
   stop. Keep it within reach every time the arm moves. The arm loses its power a moment
   later and may sink, so keep your hands clear. The Uno stays on through USB; plug the
   laptop's charger in somewhere else. A switch in the servo `+` wire, rated for the current, stops faster
   and is the better choice for a new build.
4. Before the first power-on, unplug the servos and measure between `V+` and `GND`: 5.5 to
   6.0 V is right, more than 6 V is too much for small servos.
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
