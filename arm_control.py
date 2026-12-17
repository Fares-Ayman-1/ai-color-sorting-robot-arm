"""Keyboard control for all six servos + saved poses (Uno running servo_control.ino).

Run:  python arm_control.py [COM6]
      python arm_control.py --record home red green yellow other pick_above pick
        (guided: each press of P saves the next name in the list)
Close the Arduino IDE / Serial Monitor first (it locks the port).

Keys
  Left / Right   servo 1 (channel 0)  angle -/+ step
  Up / Down      servo 2 (channel 1)  angle +/- step
  A / D          servo 3 (channel 2)  angle -/+ step
  S / W          servo 4 (channel 4)  angle -/+ step
  J / L          servo 5 (channel 7)  angle -/+ step
  Z / X          gripper (channel 8)  close / open  (check which way yours goes)
  + / -          bigger / smaller step (1..30 degrees)
  Space          center the five arm servos (90), not the gripper
  P              save the current angles as a named pose (asks for a name)
  1 ... 9        go to saved pose number 1..9 (numbers are listed on screen)
  H              go to the pose called 'home'
  G              go to a saved pose by typing its name
  q or Esc       quit
"""
import sys
import time
import msvcrt

import serial

from arm import load_poses, save_poses

_args = sys.argv[1:]
PORT = next((a for a in _args if a.upper().startswith("COM")), "COM6")
QUEUE = ([a for a in _args if not a.upper().startswith("COM") and not a.startswith("--")]
         if "--record" in _args else [])
SERVO1 = 0              # Left / Right
SERVO2 = 1              # Up / Down
SERVO3 = 2              # A / D
SERVO4 = 4              # S / W
SERVO5 = 7              # J / L
SERVO6 = 8              # Z / X  (gripper)
STEP = 5

SERVOS = (SERVO1, SERVO2, SERVO3, SERVO4, SERVO5, SERVO6)
_home = load_poses().get("home", {})
angle = {ch: _home.get(str(ch), 90) for ch in SERVOS}   # start at 'home' (90 if not saved)
sent = {ch: None for ch in SERVOS}       # last angle sent to the Uno
busy = False                          # waiting for the Uno to finish a move


def draw():
    tag = f"[P = save {QUEUE[0]!r}]  " if QUEUE else ""
    sys.stdout.write(
        "\r" + tag + f"s1:{angle[SERVO1]:3d}  s2:{angle[SERVO2]:3d}  s3:{angle[SERVO3]:3d}  "
        f"s4:{angle[SERVO4]:3d}  s5:{angle[SERVO5]:3d}  grip:{angle[SERVO6]:3d}   step {STEP:2d}   (q quit)   "
    )
    sys.stdout.flush()


def ask(prompt):
    # keys already typed are kept: they are the start of the name
    print()
    try:
        return input(prompt).strip()
    except EOFError:
        return ""


def nudge(ch, delta):
    angle[ch] = max(0, min(180, angle[ch] + delta))


def show_poses():
    names = list(load_poses())
    print("saved poses: " + ("   ".join(f"{i}={n}" for i, n in enumerate(names, 1)) or "none yet"))


def go_pose(name):
    poses = load_poses()
    if name not in poses:
        print(f"\nno pose called {name!r}")
        return
    for c, a in poses[name].items():
        if int(c) in angle:
            angle[int(c)] = a
    print(f"\ngoing to {name!r}")


def main():
    global STEP, busy
    ser = serial.Serial(PORT, 9600, timeout=0.05)
    time.sleep(2.2)                  # opening the port resets the Uno
    ser.reset_input_buffer()
    print(__doc__)
    show_poses()
    draw()
    try:
        while True:
            # --- read keys ---
            while msvcrt.kbhit():
                k = msvcrt.getwch()
                if k in ("\x00", "\xe0"):            # arrow-key prefix
                    k2 = msvcrt.getwch()
                    if k2 == "K":   nudge(SERVO1, -STEP)    # left
                    elif k2 == "M": nudge(SERVO1, +STEP)    # right
                    elif k2 == "H": nudge(SERVO2, +STEP)    # up
                    elif k2 == "P": nudge(SERVO2, -STEP)    # down
                elif k in ("q", "Q", "\x1b"):
                    return
                elif k in ("+", "="):
                    STEP = min(30, STEP + 1)
                elif k == "-":
                    STEP = max(1, STEP - 1)
                elif k in ("a", "A"):
                    nudge(SERVO3, -STEP)
                elif k in ("d", "D"):
                    nudge(SERVO3, +STEP)
                elif k in ("s", "S"):
                    nudge(SERVO4, -STEP)
                elif k in ("w", "W"):
                    nudge(SERVO4, +STEP)
                elif k in ("j", "J"):
                    nudge(SERVO5, -STEP)
                elif k in ("l", "L"):
                    nudge(SERVO5, +STEP)
                elif k in ("z", "Z"):
                    nudge(SERVO6, -STEP)
                elif k in ("x", "X"):
                    nudge(SERVO6, +STEP)
                elif k in ("p", "P"):
                    name = QUEUE.pop(0) if QUEUE else ask("save pose as: ")
                    if name:
                        poses = load_poses()
                        poses[name] = {str(c): angle[c] for c in SERVOS}
                        save_poses(poses)
                        print(f"\nsaved pose {name!r}: {poses[name]}")
                        show_poses()
                        if QUEUE:
                            print(f"next: move the arm to {QUEUE[0]!r}, then press P")
                elif k in "123456789":
                    names = list(load_poses())
                    if int(k) <= len(names):
                        go_pose(names[int(k) - 1])
                    else:
                        print(f"\nthere is no pose number {k}")
                        show_poses()
                elif k in ("h", "H"):
                    go_pose("home")
                elif k in ("g", "G"):
                    show_poses()
                    name = ask("go to pose: ")
                    if name:
                        go_pose(name)
                elif k == " ":
                    for c in SERVOS:
                        if c != SERVO6:          # leave the gripper alone
                            angle[c] = 90
                draw()

            # --- finish a pending move when the Uno replies ---
            if busy and ser.readline().startswith(b"ch "):
                busy = False

            # --- send the newest target if idle ---
            if not busy:
                for ch in SERVOS:
                    if angle[ch] != sent[ch]:
                        ser.write(f"{ch} {angle[ch]}\n".encode())
                        sent[ch] = angle[ch]
                        busy = True
                        break
            time.sleep(0.01)
    finally:
        ser.close()
        print("\nbye")


if __name__ == "__main__":
    try:
        main()
    except serial.SerialException as e:
        print(f"Cannot open {PORT}: {e}\nClose the Arduino IDE / Serial Monitor and retry.")
