"""Calibrate the arm's kinematics, step by step. Saves everything in kinematics.json.

Run:  python kin_calibrate.py [camera]          (camera number, default 0)
      python kin_calibrate.py --lengths         type the 5 lengths again
Close arm_control.py, sort_fixed.py, teach.py first (they hold COM6 / the camera).

STEP 1 - lengths (asked in this terminal the first time). Ruler, millimetres, measured
         from the CENTRE of one joint's turning axis (the servo shaft / screw) to the next.

STEP 2 - joint reference poses (in the video window). Move the arm with the usual keys
         until it is in the pose written in the list, then press that number (1..8).
         Judge "straight up" and "level" by eye from the side (a phone level app helps).

STEP 3 - camera points (in the video window), 6 to 9 of them spread over the area
         where objects will be picked up:
           b      once: arm at home, no object in view -> remember the empty table
           SPACE  object on the table, arm at home (out of view) -> camera position
           move the gripper down AROUND the object, exactly as it should grab it
           Enter  save the point (the arm's own kinematics says where the gripper is)
           h      lift and go home, move the object somewhere else, repeat
           n      delete the last point
STEP 4 - gripper: open it wide enough for the object -> o ; closed on the object -> k
TEST   - object on the table, arm at home:  t = go above it,  y = go down onto it,  h = home

Keys to move: Left/Right Up/Down  A/D  S/W  J/L  Z/X(gripper)   + - step size   q quit
"""
import sys

import cv2
import numpy as np
import serial

import detect
import kinematics as kin
from arm import GRIPPER, PORT, load_poses
from teach import ARROWS, LETTERS, Mover

REFS = [  # key, joint, real angle, instruction
    ("1", "base", 0, "BASE: arm points along one edge of the board (= forward)"),
    ("2", "base", 90, "BASE: from there, a quarter turn LEFT (anticlockwise)"),
    ("3", "shoulder", 90, "SHOULDER: upper arm straight UP"),
    ("4", "shoulder", 0, "SHOULDER: upper arm LEVEL, reaching forward"),
    ("5", "elbow", 0, "ELBOW: upper arm up, forearm ALSO straight up (one line)"),
    ("6", "elbow", -90, "ELBOW: upper arm up, forearm LEVEL pointing forward"),
    ("7", "wrist", 0, "WRIST: forearm level, gripper ALSO level (in line)"),
    ("8", "wrist", -90, "WRIST: forearm level, gripper pointing straight DOWN"),
]
KEYS_FOR = {0: "Left/Right", 1: "Up/Down", 2: "A/D", 4: "S/W", 7: "J/L", 8: "Z/X"}
LENGTH_HELP = {
    "base_height": "table surface -> shoulder axis (straight up)",
    "shoulder_offset": "base turning axis -> shoulder axis, sideways (0 if it sits right on top)",
    "upper_arm": "shoulder axis -> elbow axis",
    "forearm": "elbow axis -> wrist axis (the joint that tilts the gripper)",
    "gripper": "wrist axis -> middle of the fingertips, where the object is held",
}
PANEL_W = 540


def ask_lengths(cfg):
    print("\nSTEP 1: lengths in millimetres, measured centre of axis to centre of axis.")
    for name in kin.LENGTH_NAMES:
        old = cfg["lengths"].get(name)
        while True:
            txt = input(f"  {name:16s} {LENGTH_HELP[name]}" + (f" [{old}]" if old is not None else "") + ": ").strip()
            if not txt and old is not None:
                break
            try:
                v = float(txt)
                if 0 <= v <= 500:
                    cfg["lengths"][name] = v
                    break
            except ValueError:
                pass
            print("    type a number of millimetres, e.g. 105")
    kin.save(cfg)
    print("  saved.\n")


def refit(cfg):
    """Recompute every camera point's position from its saved servo numbers, then fit."""
    cam = cfg["camera"]
    if kin.missing(cfg, need_camera=False):
        cam["H"], cam["grasp_z"] = None, None
        return []
    for p in cam["points"]:
        p["xyz"] = [round(v, 1) for v in kin.fk(cfg, {int(c): a for c, a in p["servos"].items()})]
    cam["H"], res, cam["grasp_z"] = kin.fit_camera(cam["points"])
    return res


def panel(cfg, angle, step, res, live):
    img = np.full((480, PANEL_W, 3), 30, np.uint8)
    y = 18

    def line(text, color=(230, 230, 230), bold=False):
        nonlocal y
        cv2.putText(img, text, (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.42, color, 2 if bold else 1)
        y += 17

    L = cfg["lengths"]
    line("1 LENGTHS mm" + ("" if all(L.get(n) is not None for n in kin.LENGTH_NAMES)
                           else "  (missing: restart with --lengths)"), bold=True)
    line("  " + "  ".join(f"{n.split('_')[0][:5]} " + (f"{L[n]:.0f}" if L.get(n) is not None else "-")
                          for n in kin.LENGTH_NAMES))
    line("2 JOINT POSES: get the arm there, press the number", bold=True)
    for key, name, deg, text in REFS:
        saved = {r[1]: r[0] for r in cfg["joints"][name]["refs"]}
        done = deg in saved
        line(f" {key} {'OK ' if done else '   '}{text}"[:68], (120, 230, 120) if done else (230, 230, 230))
    line(f"   keys: base {KEYS_FOR[cfg['joints']['base']['ch']]}, shoulder "
         f"{KEYS_FOR[cfg['joints']['shoulder']['ch']]}, elbow {KEYS_FOR[cfg['joints']['elbow']['ch']]}, "
         f"wrist pitch {KEYS_FOR.get(cfg['joints']['wrist']['ch'], '?')}")
    r = cfg["wrist_roll"]
    line(f"   roll {KEYS_FOR.get(r['ch'], '?')} (ch {r['ch']}) is not calibrated; IK holds it at {r['deg']}")
    cam = cfg["camera"]
    line("3 CAMERA POINTS: b, SPACE, move gripper round it, Enter", bold=True)
    fit = f", fit error max {max(res):.1f} mm" if res else ""
    line(f"   {len(cam['points'])} points (need 4, best 6-9){fit}")
    gh = kin.fit_grasp_height(cam["points"]) if res else None
    if gh:
        near, far = (gh["z0"] + gh["slope"] * gh[k] for k in ("r_min", "r_max"))
        line(f"   grab height follows reach: {near:.0f} mm at {gh['r_min']:.0f} mm -> "
             f"{far:.0f} mm at {gh['r_max']:.0f} mm")
    g = cfg["gripper"]
    line(f"4 GRIPPER: o open = {g['open']}   k closed = {g['closed']}", bold=True)
    y += 6
    if live:
        (x, yy, z), pitch = live
        line(f"gripper now: x {x:.0f}  y {yy:.0f}  z {z:.0f} mm   pitch {pitch:.0f}", (0, 220, 255), True)
    else:
        line("gripper now: (needs lengths + all 8 poses)", (150, 150, 150))
    line(f"servos: " + " ".join(f"{c}:{angle[c]}" for c in sorted(angle)) + f"  step {step}")
    todo = kin.missing(cfg)
    y += 6
    line("READY: test with t, then y" if not todo else "still to do: " + todo[0], (0, 255, 255), True)
    return img


def live_fk(cfg, angle):
    if kin.missing(cfg, need_camera=False):
        return None
    a = {n: kin.servo_to_joint(cfg, n, angle[cfg["joints"][n]["ch"]]) for n in kin.JOINT_NAMES}
    xyz, pitch, _ = kin.fk_angles(cfg["lengths"], a["base"], a["shoulder"], a["elbow"], a["wrist"])
    return xyz, pitch


def main(argv):
    cfg = kin.load()
    if "--lengths" in argv or any(cfg["lengths"].get(n) is None for n in kin.LENGTH_NAMES):
        print(__doc__)
        ask_lengths(cfg)
    index = next((int(a) for a in argv if a.isdigit()), cfg["camera"].get("index", 0))
    cfg["camera"]["index"] = index
    home = {int(c): a for c, a in load_poses().get("home", {}).items()}
    if not home:
        print("Save a 'home' pose first (arm_control.py, key P).")
        return 1
    cap = detect.open_camera(index)
    if cap is None:
        print(f"No picture from camera {index}: steps 1, 2 and 4 still work, camera points need it.")
    print("The arm moves to home now - keep clear.")
    try:
        mover = Mover(home)
    except serial.SerialException as e:
        if cap:
            cap.release()
        print(f"Cannot open {PORT}: {e}\nClose arm_control.py / other scripts and retry.")
        return 1

    res = refit(cfg)
    background, pending, target, step = None, None, None, 3
    vision = detect.load_settings()                 # the work-area box set in detect.py
    roi, min_area = vision["roi"], vision["min_area"]
    stages = []          # moves to do one after another: each starts when the arm has stopped
    arm_joints = [c for c in (0, 2, 4, 7) if c in home]
    message = "Step 2: get the arm into pose 1 and press 1" if not cfg["joints"]["base"]["refs"] else ""
    blank = np.zeros((480, 640, 3), np.uint8)
    try:
        while True:
            frame = blank
            if cap is not None:
                ok, f = cap.read()
                frame = cv2.resize(f, (640, 480)) if ok else blank
            mover.tick()
            if stages and mover.idle():
                for ch, deg in stages.pop(0).items():
                    mover.set(ch, deg)
            objects = detect.detect(frame, roi, background, min_area) if background is not None else []
            view = detect.draw(frame, objects, roi, background is not None, min_area)
            for p in cfg["camera"]["points"]:
                cv2.drawMarker(view, tuple(int(v) for v in p["pixel"]), (255, 0, 255), cv2.MARKER_CROSS, 14, 2)
            if pending:
                cv2.circle(view, tuple(pending), 10, (255, 0, 255), 2)
            cv2.rectangle(view, (0, 452), (640, 480), (0, 0, 0), -1)
            cv2.putText(view, message, (8, 471), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
            cv2.imshow("kin_calibrate", np.hstack([view, panel(cfg, mover.angle, step, res, live_fk(cfg, mover.angle))]))
            key = cv2.waitKeyEx(10)
            if cv2.getWindowProperty("kin_calibrate", cv2.WND_PROP_VISIBLE) < 1:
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
                mover.set(ch, mover.angle[ch] + sign * (step * 4 if ch == GRIPPER else step))
            elif k == "q" or key == 27:
                return 0
            elif k in ("+", "="):
                step = min(15, step + 1)
            elif k == "-":
                step = max(1, step - 1)
            elif k == "h":
                stages = [{1: home[1]}, {c: home[c] for c in arm_joints}]   # shoulder up first
                target = None
                message = "going home"
            elif k in "12345678":
                _, name, deg, text = REFS[int(k) - 1]
                j = cfg["joints"][name]
                servo = mover.angle[j["ch"]]
                refs = [r for r in j["refs"] if r[1] != deg] + [[servo, deg]]
                if len(refs) == 2 and abs(refs[0][0] - refs[1][0]) < 10:
                    message = f"{name}: both poses have nearly the same servo number - check the pose"
                else:
                    j["refs"] = sorted(refs, key=lambda r: -r[1])
                    res = refit(cfg)
                    kin.save(cfg)
                    message = f"saved pose {k}: {name} {deg} deg = servo {servo}"
            elif k == "o":
                cfg["gripper"]["open"] = mover.angle[GRIPPER]
                kin.save(cfg)
                message = f"gripper OPEN = {cfg['gripper']['open']}"
            elif k == "k":
                cfg["gripper"]["closed"] = mover.angle[GRIPPER]
                kin.save(cfg)
                message = f"gripper CLOSED = {cfg['gripper']['closed']}"
            elif k == "b":
                if cap is None:
                    message = "no camera"
                else:
                    background = frame.copy()
                    message = "empty table remembered. Put ONE object down, press SPACE"
            elif k == " ":
                if background is None:
                    message = "press b first (arm at home, no object in view)"
                elif len(objects) != 1:
                    message = f"need exactly 1 object in view, I see {len(objects)}"
                else:
                    pending = [int(v) for v in objects[0]["center"]]
                    message = "now move the gripper down AROUND the object, then Enter"
            elif key == 13:
                if not pending:
                    message = "press SPACE first"
                elif kin.missing(cfg, need_camera=False):
                    message = "finish lengths and the 8 joint poses first"
                else:
                    servos = {str(c): mover.angle[c] for c in mover.angle}
                    cfg["camera"]["points"].append({"pixel": pending, "servos": servos})
                    pending = None
                    res = refit(cfg)
                    kin.save(cfg)
                    message = f"point {len(cfg['camera']['points'])} saved. Press h, move the object, repeat"
            elif k == "n":
                if cfg["camera"]["points"]:
                    cfg["camera"]["points"].pop()
                    res = refit(cfg)
                    kin.save(cfg)
                    message = f"deleted, {len(cfg['camera']['points'])} points left"
            elif k == "t":
                if kin.missing(cfg, need_camera=False) or cfg["camera"]["H"] is None:
                    message = "calibrate first: " + ", ".join(kin.missing(cfg))
                elif len(objects) != 1:
                    message = f"need exactly 1 object in view, I see {len(objects)}"
                else:
                    got, info = kin.targets_for_pixel(cfg, objects[0]["center"])
                    if got is None:
                        message = "can't reach: " + info
                    else:
                        above, target = got
                        stages = [{GRIPPER: cfg["gripper"]["open"]}] if cfg["gripper"]["open"] is not None else []
                        stages += [{1: home[1]},                                   # shoulder up
                                   {c: a for c, a in above.items() if c != 1},     # turn + reach, high
                                   {1: above[1]}]                                  # shoulder down last
                        x, y, z = info
                        message = f"going above ({x:.0f}, {y:.0f}) mm. When it stops: y = go down"
            elif k == "y":
                if target is None or stages or not mover.idle():
                    message = "press t first and wait until the arm stops"
                else:
                    stages = [dict(target)]
                    target = None
                    message = "down. Is the gripper around the object? Close with z/x to try. h = home"
    finally:
        mover.close()
        if cap is not None:
            cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
