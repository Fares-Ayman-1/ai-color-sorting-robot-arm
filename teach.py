"""Teach the arm where the camera sees things.

Run:  python teach.py [camera]        (close arm_control.py and detect.py first)

Everything happens in the VIDEO WINDOW (click it first).

Move the arm (same keys as arm_control.py)
  Left/Right  Up/Down   A/D   S/W   J/L   Z/X(gripper)     + - step     h = go home

Once
  b    work area is empty: remember it
  o    this gripper angle is OPEN
  k    this gripper angle is CLOSED (holding the object)

For every spot (do about 9: corners, edge middles, center of the white box)
  1. arm at home (out of the picture), object on the spot -> SPACE   (camera position)
  2. move the arm ABOVE the object, gripper open          -> u       (needed on the 1st spot,
                                                                      optional afterwards)
  3. lower to the grabbing position                       -> Enter   (spot saved)
  Then lift, press h, move the object to the next spot.
  n    delete the last saved spot

Test (after 3 or more spots, arm at home, object inside the dotted area)
  t    move ABOVE the detected object
  y    then lower onto it
  q    quit
"""
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import serial

import detect
from arm import GRIPPER, PORT, load_poses

TEACH_FILE = Path(__file__).with_name("teach.json")
JOINTS = [0, 1, 2, 4, 7]
ARROWS = {2424832: (0, -1), 2555904: (0, +1), 2490368: (1, +1), 2621440: (1, -1)}
LETTERS = {"a": (2, -1), "d": (2, +1), "s": (4, -1), "w": (4, +1),
           "j": (7, -1), "l": (7, +1), "z": (GRIPPER, -1), "x": (GRIPPER, +1)}


# ---------------------------------------------------------------- data and math

def load_teach():
    data = {"open": None, "closed": None, "above_offset": None, "spots": []}
    if TEACH_FILE.exists():
        data.update(json.loads(TEACH_FILE.read_text(encoding="utf-8")))
    return data


def save_teach(data):
    TEACH_FILE.write_text(json.dumps(data, indent=2), encoding="utf-8")


def interpolate(points, values, query):
    """Thin-plate spline: exact at the taught points, smooth in between."""
    p = np.asarray(points, float) / 640.0
    q = np.asarray(query, float) / 640.0
    v = np.asarray(values, float)
    n = len(p)

    def kernel(a, b):
        r = np.linalg.norm(a[:, None, :] - b[None, :, :], axis=2)
        return np.where(r > 0, r * r * np.log(np.where(r > 0, r, 1)), 0.0)

    P = np.hstack([np.ones((n, 1)), p])
    A = np.block([[kernel(p, p) + 1e-9 * np.eye(n), P], [P.T, np.zeros((3, 3))]])
    rhs = np.vstack([v, np.zeros((3, v.shape[1]))])
    coef = np.linalg.lstsq(A, rhs, rcond=None)[0]
    row = np.hstack([kernel(q[None, :], p), np.ones((1, 1)), q[None, :]])
    return (row @ coef)[0]


def hull_of(data):
    if len(data["spots"]) < 3:
        return None
    pts = np.array([s["pixel"] for s in data["spots"]], np.int32)
    hull = cv2.convexHull(pts)
    return hull if cv2.contourArea(hull) > 500 else None      # not all in a line


def angles_for(data, pixel):
    """(above, pick) joint angles for a camera pixel, or None if outside the taught area."""
    hull = hull_of(data)
    if hull is None or cv2.pointPolygonTest(hull, (float(pixel[0]), float(pixel[1])), True) < -20:
        return None
    points = [s["pixel"] for s in data["spots"]]
    pick = [[s["pick"][str(c)] for c in JOINTS] for s in data["spots"]]
    above = []
    for s, row in zip(data["spots"], pick):
        if s.get("above"):
            above.append([s["above"][str(c)] for c in JOINTS])
        else:
            above.append([a + data["above_offset"][str(c)] for a, c in zip(row, JOINTS)])

    def solve(values):
        out = np.clip(np.round(interpolate(points, values, pixel)), 0, 180)
        return {c: int(a) for c, a in zip(JOINTS, out)}

    return solve(above), solve(pick)


# ---------------------------------------------------------------- arm (non-blocking)

class Mover:
    """Sends one servo command at a time so the video never freezes."""

    def __init__(self, start):
        self.ser = serial.Serial(PORT, 9600, timeout=0.01)
        time.sleep(2.2)                       # opening the port resets the Uno
        self.ser.reset_input_buffer()
        self.angle = dict(start)
        self.queue = [(c, a) for c, a in start.items()]
        self.busy_since = None
        self.buffer = b""

    def set(self, ch, deg):
        deg = max(0, min(180, int(deg)))
        self.angle[ch] = deg
        self.queue = [(c, a) for c, a in self.queue if c != ch] + [(ch, deg)]

    def go(self, pose):
        for ch in sorted(pose, key=lambda c: (c == GRIPPER, c)):   # gripper last
            self.set(ch, pose[ch])

    def idle(self):
        return not self.queue and self.busy_since is None

    def tick(self):
        if self.busy_since is not None:
            self.buffer += self.ser.read(200)
            if b"\n" in self.buffer or time.time() - self.busy_since > 15:
                self.busy_since = None
        if self.busy_since is None and self.queue:
            ch, deg = self.queue.pop(0)
            self.buffer = b""
            self.ser.write(f"{ch} {deg}\n".encode())
            self.busy_since = time.time()

    def close(self):
        self.ser.close()


# ---------------------------------------------------------------- screen

def draw(frame, objects, roi, data, pending, message, arm_angle, step, learned):
    view = detect.draw(frame, objects, roi, learned, 800)
    cv2.rectangle(view, (0, view.shape[0] - 24), (view.shape[1], view.shape[0]), (0, 0, 0), -1)
    cv2.rectangle(view, (0, 0), (view.shape[1], 46), (0, 0, 0), -1)
    for i, s in enumerate(data["spots"], 1):
        u, v = s["pixel"]
        cv2.drawMarker(view, (u, v), (255, 0, 255), cv2.MARKER_CROSS, 14, 2)
        cv2.putText(view, str(i), (u + 6, v + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 1)
    hull = hull_of(data)
    if hull is not None:
        pts = hull[:, 0, :]
        for a, b in zip(pts, np.roll(pts, -1, axis=0)):
            for t in np.arange(0, 1, 0.08):
                p = (a + (b - a) * t).astype(int)
                cv2.circle(view, (int(p[0]), int(p[1])), 1, (255, 0, 255), -1)
    if pending:
        cv2.circle(view, tuple(pending["pixel"]), 10, (255, 0, 255), 2)
    status = (f"spots {len(data['spots'])}  open {data['open']}  closed {data['closed']}  step {step}  "
              + " ".join(f"{c}:{arm_angle[c]}" for c in JOINTS + [GRIPPER]))
    cv2.putText(view, status, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    cv2.putText(view, message, (8, 38), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
    cv2.putText(view, "SPACE spot  u above  Enter save  o/k grip  t/y test  h home  b empty  q quit",
                (8, view.shape[0] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1)
    return view


def main(argv):
    index = int(argv[0]) if argv else 1
    home = load_poses().get("home")
    if not home:
        print("Save a 'home' pose first (arm_control.py, key P).")
        return 1
    home = {int(c): a for c, a in home.items()}
    cap = detect.open_camera(index)
    if cap is None:
        print(f"No picture from camera {index}. Close detect.py / the Camera app and retry.")
        return 1
    print(__doc__)
    print("The arm moves to home now - keep clear.")
    try:
        mover = Mover(home)
    except serial.SerialException as e:
        cap.release()
        print(f"Cannot open {PORT}: {e}\nClose arm_control.py / other scripts and retry.")
        return 1

    data = load_teach()
    roi = detect.load_settings()["roi"]
    background, pending, target, step = None, None, None, 3
    message = "Empty the work area and press b"

    def joints_now():
        return {str(c): mover.angle[c] for c in JOINTS}

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print("camera stopped")
                return 1
            mover.tick()
            objects = detect.detect(frame, roi, background, 800)
            cv2.imshow("teach", draw(frame, objects, roi, data, pending, message,
                                     mover.angle, step, background is not None))
            key = cv2.waitKeyEx(10)
            if cv2.getWindowProperty("teach", cv2.WND_PROP_VISIBLE) < 1:
                return 0
            if key < 0:
                continue
            if key in ARROWS:
                ch, sign = ARROWS[key]
                mover.set(ch, mover.angle[ch] + sign * step)
                continue
            if key > 255:
                continue
            k = chr(key).lower()
            if k in LETTERS:
                ch, sign = LETTERS[k]
                size = step * 4 if ch == GRIPPER else step      # the gripper needs bigger steps
                mover.set(ch, mover.angle[ch] + sign * size)
            elif k == "q" or key == 27:
                return 0
            elif k in ("+", "="):
                step = min(15, step + 1)
            elif k == "-":
                step = max(1, step - 1)
            elif k == "h":
                mover.go({c: a for c, a in home.items() if c != GRIPPER})
                message = "going home"
            elif k == "b":
                background = frame.copy()
                message = "empty area remembered"
            elif k == "o":
                data["open"] = mover.angle[GRIPPER]
                save_teach(data)
                message = f"gripper OPEN = {data['open']}"
            elif k == "k":
                data["closed"] = mover.angle[GRIPPER]
                save_teach(data)
                message = f"gripper CLOSED = {data['closed']}"
            elif k == " ":
                if len(objects) != 1:
                    message = f"need exactly 1 object in the picture, I see {len(objects)}"
                else:
                    pending = {"pixel": list(objects[0]["center"]), "above": None}
                    message = f"spot at {pending['pixel']}: move above it (u), then grab position (Enter)"
            elif k == "u":
                if not pending:
                    message = "press SPACE first"
                else:
                    pending["above"] = joints_now()
                    message = "above saved: now lower to the grab position and press Enter"
            elif key == 13:
                if not pending:
                    message = "press SPACE first"
                elif not pending["above"] and not data["above_offset"]:
                    message = "first spot: save the ABOVE position (u) before Enter"
                else:
                    pick = joints_now()
                    if pending["above"] and not data["above_offset"]:
                        data["above_offset"] = {c: pending["above"][c] - pick[c] for c in pick}
                    data["spots"].append({"pixel": pending["pixel"], "pick": pick,
                                          "above": pending["above"]})
                    save_teach(data)
                    pending = None
                    message = f"spot {len(data['spots'])} saved. Lift, press h, move the object."
            elif k == "n":
                if data["spots"]:
                    data["spots"].pop()
                    if not data["spots"]:
                        data["above_offset"] = None
                    save_teach(data)
                    message = f"deleted, {len(data['spots'])} spots left"
            elif k == "t":
                if not objects:
                    message = "no object seen"
                else:
                    target = angles_for(data, objects[0]["center"])
                    if target is None:
                        message = "object is outside the taught area (or fewer than 3 spots)"
                    else:
                        if data["open"] is not None:
                            mover.set(GRIPPER, data["open"])
                        mover.go(target[0])
                        message = f"moving above {objects[0]['color']} object; press y to lower"
            elif k == "y":
                if target is None or not mover.idle():
                    message = "press t first and wait until the arm stops"
                else:
                    mover.go(target[1])
                    message = "lowering. Close with z/x to try the grip, h = home"
                    target = None
    finally:
        mover.close()
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
