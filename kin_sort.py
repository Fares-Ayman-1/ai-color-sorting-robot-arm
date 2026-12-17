"""Sort with inverse kinematics: the camera finds the object ANYWHERE in the calibrated
area, works out where it is on the table (mm), inverse kinematics turns that into servo
angles, the arm picks it up and drops it in the bin for its colour.

Needs:  kinematics.json   lengths + 8 joint poses + 4..9 camera points + gripper
                          (python kin_calibrate.py)
        poses.json        home, red, green, yellow, other   (arm_control.py, key P)

Run (close kin_calibrate.py, arm_control.py, sort_fixed.py first):
    python kin_sort.py [camera]           press g to sort the object shown (safe)
    python kin_sort.py [camera] --auto    sort every object it sees, no key needed
    add --record to save the webcam picture during every pick (recordings\\<time>_<colour>\\:
        sheet.jpg = one picture after each move, moves.txt = what was sent, frames\\ = all)
Keys in the video window:  g sort   b remember the EMPTY table (arm at home)   q quit
Exactly one object, holding still. Switch the servo power off to stop the arm instantly.
"""
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

import arm as armlib
import detect
import kinematics as kin
import sort as sortlib
from arm import Arm, load_poses

BINS = {"red", "green", "yellow"}           # anything else -> "other"
STILL_FRAMES, STILL_PIXELS = 12, 6
SETTLE = 0.3


def cycle(arm, poses, cfg, above, grasp, color):
    """Pick at the computed angles and drop into the colour's bin. Returns the bin name."""
    home = {int(c): a for c, a in poses["home"].items()}
    bin_name = color if color in BINS else "other"
    g = armlib.GRIPPER
    step = lambda name: setattr(arm, "label", name) if hasattr(arm, "label") else None
    step("open gripper")
    arm.move_many({g: cfg["gripper"]["open"]})
    step("go above object")
    sortlib.carry_joints(arm, home, above)      # shoulder up, turn + reach, shoulder down
    step("down to object")
    arm.move_many(grasp)                        # straight down around the object
    step("close gripper")
    arm.move_many({g: cfg["gripper"]["closed"]})
    time.sleep(SETTLE)
    step("lift")
    arm.move_many(above)                        # lift
    step(f"carry to {bin_name}")
    sortlib.carry(arm, poses, bin_name)
    step("open over bin")
    arm.move_many({g: cfg["gripper"]["open"]})
    time.sleep(SETTLE)
    step("back home")
    sortlib.carry(arm, poses, "home")
    return bin_name


class Recorder:
    """Saves webcam frames while the arm moves, and every move sent, for one pick."""

    def __init__(self, cap, arm, folder):
        self.cap, self.arm, self.folder = cap, arm, folder
        (folder / "frames").mkdir(parents=True, exist_ok=True)
        self.frames, self.moves, self.label = [], [], ""
        self.t0 = time.time()
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._grab, daemon=True)

    # the arm goes through here so every move is logged with its step name
    def move_many(self, targets, timeout=30.0):
        t = time.time()
        self.arm.move_many(targets, timeout)
        self.moves.append((t - self.t0, time.time() - self.t0, self.label, dict(targets)))

    def move(self, ch, deg, timeout=15.0):
        self.move_many({ch: deg}, timeout)

    def _grab(self):
        n = 0
        while not self.stop.is_set():
            ok, f = self.cap.read()
            if not ok:
                continue
            n += 1
            if n % 2:
                continue
            t = time.time() - self.t0
            small = cv2.resize(f, (320, 240))
            self.frames.append((t, small))
            cv2.imwrite(str(self.folder / "frames" / f"{t * 1000:06.0f}ms.jpg"), small)

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *exc):
        time.sleep(0.5)
        self.stop.set()
        self.thread.join()

    def save(self, seen_view, info, error=None):
        def tile(img, text):
            img = cv2.resize(img, (320, 240))
            cv2.rectangle(img, (0, 0), (320, 22), (0, 0, 0), -1)
            cv2.putText(img, text, (5, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
            return img
        tiles = [tile(seen_view.copy(), "0. seen (when g was pressed)")]
        for i, (t1, t2, label, _) in enumerate(self.moves, 1):
            before = [f for t, f in self.frames if t <= t2 + 0.05]
            if before:
                tiles.append(tile(before[-1].copy(), f"{i}. {label}  {t2:.1f}s"))
        if self.frames:
            tiles.append(tile(self.frames[-1][1].copy(), f"end  {self.frames[-1][0]:.1f}s"))
        while len(tiles) % 4:
            tiles.append(np.zeros((240, 320, 3), np.uint8))
        sheet = np.vstack([np.hstack(tiles[r:r + 4]) for r in range(0, len(tiles), 4)])
        cv2.imwrite(str(self.folder / "sheet.jpg"), sheet)
        lines = [info, f"error: {error}" if error else "finished", "",
                 " #  start   end   step               servos sent"]
        for i, (t1, t2, label, targets) in enumerate(self.moves, 1):
            lines.append(f"{i:2d}  {t1:5.1f} {t2:5.1f}  {label:18s} "
                         + "  ".join(f"ch{c}={int(round(d))}" for c, d in targets.items()))
        (self.folder / "moves.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")


def draw_area(view, cfg):
    pts = np.array([p["pixel"] for p in cfg["camera"]["points"]], np.int32)
    if len(pts) >= 3:
        hull = cv2.convexHull(pts)[:, 0, :]
        for a, b in zip(hull, np.roll(hull, -1, axis=0)):
            for t in np.arange(0, 1, 0.06):
                p = (a + (b - a) * t).astype(int)
                cv2.circle(view, (int(p[0]), int(p[1])), 1, (255, 0, 255), -1)


def main(argv):
    auto = "--auto" in argv
    record = "--record" in argv
    cfg = kin.load()
    poses = load_poses()
    bad = kin.missing(cfg) + [f"pose '{n}'" for n in ("home", "red", "green", "yellow", "other") if n not in poses]
    if bad:
        print("Not ready, still missing:")
        for b in bad:
            print("  -", b)
        print("Run: python kin_calibrate.py")
        return 1
    index = next((int(a) for a in argv if a.isdigit()), cfg["camera"].get("index", 0))
    cap = detect.open_camera(index)
    if cap is None:
        print(f"No picture from camera {index}. Close other camera programs, or try another number.")
        return 1
    print(__doc__)
    try:
        arm = Arm()
    except Exception as e:
        cap.release()
        print(f"Cannot open {armlib.PORT}: {e}\nClose other scripts and retry.")
        return 1
    print("Arm moving to home - keep clear.")
    sortlib.carry(arm, poses, "home")
    background, still, last = None, 0, None
    vision = detect.load_settings()                 # the work-area box set in detect.py
    roi, min_area = vision["roi"], vision["min_area"]
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print("camera stopped")
                return 1
            frame = cv2.resize(frame, (640, 480))
            objects = detect.detect(frame, roi, background, min_area) if background is not None else []
            ready, note = None, "press b: arm at home, no object in view" if background is None else "waiting for one object"
            if len(objects) == 1:
                o = objects[0]
                moved = last is None or max(abs(o["center"][0] - last[0]), abs(o["center"][1] - last[1])) > STILL_PIXELS
                still = 0 if moved else still + 1
                last = o["center"]
                if not kin.inside_area(cfg, o["center"]):
                    note = "outside the calibrated area (dotted line)"
                elif still < STILL_FRAMES:
                    note = "holding still..."
                else:
                    got, info = kin.targets_for_pixel(cfg, o["center"])
                    if got is None:
                        note = "can't reach " + info
                    else:
                        ready = (o, got, info)
                        x, y, _ = info
                        note = f"{o['color']} at ({x:.0f}, {y:.0f}) mm" + ("" if auto else " - press g")
            else:
                still, last = 0, None
                if len(objects) > 1:
                    note = f"{len(objects)} objects: leave only one"
            view = detect.draw(frame, objects, roi, background is not None, min_area)
            draw_area(view, cfg)
            cv2.putText(view, note, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            cv2.imshow("kin_sort", view)
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q") or cv2.getWindowProperty("kin_sort", cv2.WND_PROP_VISIBLE) < 1:
                return 0
            if key == ord("b"):
                background = frame.copy()
                print("empty table remembered")
            if ready and (auto or key == ord("g")):
                o, (above, grasp), (x, y, z) = ready
                print(f"picking {o['color']} object at pixel {o['center']} = ({x:.0f}, {y:.0f}) mm,"
                      f" grab height {z:.1f} mm ...")
                if not record:
                    try:
                        print(f"  done: dropped in '{cycle(arm, poses, cfg, above, grasp, o['color'])}'")
                    except Exception as e:
                        print(f"  stopped: {e}")
                        return 1
                else:
                    folder = Path(__file__).with_name("recordings") / time.strftime(f"%Y%m%d-%H%M%S_{o['color']}")
                    info = (f"{o['color']} object at pixel {list(o['center'])} = x {x:.1f} y {y:.1f} mm, "
                            f"grab height {z:.1f} mm\nabove: {above}\ngrasp: {grasp}")
                    error = None
                    with Recorder(cap, arm, folder) as rec:
                        try:
                            print(f"  done: dropped in '{cycle(rec, poses, cfg, above, grasp, o['color'])}'")
                        except Exception as e:
                            error = e
                    rec.save(view, info, error)
                    print(f"  recorded: {folder}")
                    if error:
                        print(f"  stopped: {error}")
                        return 1
                still, last = 0, None
                for _ in range(15):                 # drop stale frames after the move
                    cap.read()
    finally:
        arm.close()
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
