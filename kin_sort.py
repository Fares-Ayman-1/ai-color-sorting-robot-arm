"""Sort with inverse kinematics: the camera finds the object ANYWHERE in the calibrated
area, works out where it is on the table (mm), inverse kinematics turns that into servo
angles, the arm picks it up and drops it in the bin for its colour.

Needs:  kinematics.json   lengths + 8 joint poses + 4..9 camera points + gripper
                          (python kin_calibrate.py)
        poses.json        home, red, green, yellow, other   (arm_control.py, key P)

Run (close kin_calibrate.py, arm_control.py, sort_fixed.py first):
    python kin_sort.py                    automatic: put blocks down, take your hand away
    python kin_sort.py --manual           waits for the key g before every pick
    add --record to save the webcam picture during every pick (recordings\\<time>_<colour>\\:
        sheet.jpg = one picture after each move, moves.txt = what was sent, frames\\ = all)
Keys in the video window:  p pause / go on   b learn the empty table again   q quit
It finds the camera that sees the white table by itself (add a number to try that one first).
It learns the empty table by itself at the start (blocks may already be on it).
Hand in view: the arm stops, and goes on by itself 1 second after the hand is gone.
If it says so but there is no hand: press b, then it learns that spot as part of the table.
Shadows are ignored. Put down as many blocks as you like: it sorts them one after another,
the one with the most room around it first. The open gripper needs space: leave about one
and a half block widths free between the blocks.
The camera can miss a hand: the switch of the power strip is the real emergency stop.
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
CLEAR_S = 1.0               # the hand must be gone this long before the arm goes on
QUIET_S = 0.8               # nothing may move in the picture this long before a pick
MAX_MISSES = 3              # then leave a block alone until somebody moves it
ARM_SEEN = 0.03             # share of the picture the arm must cover when it is down at a block
NOT_MOVED = ("The arm did not move. Switch the power strip off and fold the arm up to home by hand: it may jump "
             "later. Check the servo power (V+, GND) and the SDA and SCL wires (loose or swapped?), then switch on")


def cycle(arm, poses, cfg, above, grasp, color, arm_seen=lambda: True):
    """Pick at the computed angles and drop into the colour's bin. Returns the bin name,
    or None if a hand came in before the grab: the block may have moved, so look again.
    arm_seen() tells whether the camera saw the arm come down. The Uno can't know: it answers
    "moved" even when the servo board gets no power or no commands."""
    home = {int(c): a for c, a in poses["home"].items()}
    bin_name = color if color in BINS else "other"
    g = armlib.GRIPPER
    step = lambda name: setattr(arm, "label", name) if hasattr(arm, "label") else None
    stops = getattr(arm, "interrupted", 0)
    disturbed = lambda: getattr(arm, "interrupted", 0) != stops
    step("open gripper")
    arm.move_many({g: cfg["gripper"]["open"]})
    if disturbed():
        return None
    step("go above object")
    sortlib.carry_joints(arm, home, above)      # shoulder up, turn + reach, shoulder down
    if not disturbed():
        step("down to object")
        arm.move_many(grasp)                    # straight down around the object
        if disturbed():
            step("up again")
            arm.move_many(above)
    if disturbed():
        step("back home")
        sortlib.carry(arm, poses, "home")
        return None
    if not arm_seen():
        step("back home")
        sortlib.carry(arm, poses, "home")       # so the servo board waits with the home angles
        raise RuntimeError(NOT_MOVED)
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


def same_places(a, b):
    """Are the blocks in list b (centers) still where they were in list a?"""
    return len(a) == len(b) and all(
        any(max(abs(p[0] - q[0]), abs(p[1] - q[1])) <= STILL_PIXELS for q in a) for p in b)


def choose(cfg, blocks, misses):
    """Which block to pick next: one the arm can reach and has room for. Blocks it has not
    missed yet come first, then the one with the most room around it.

    misses: {center: how often it was not picked up}.
    Returns ((block, (above, grasp), (x, y, z)), None) or (None, why not)."""
    best, why = None, []
    for o in blocks:
        tries = next((n for c, n in misses.items() if near(c, o["center"])), 0)
        others = [p for p in blocks if p is not o]
        zone = kin.gripper_zone(cfg, o["center"], o["middle"])
        if not kin.inside_area(cfg, o["center"]):
            why.append("outside the dotted line")
        elif o["several"]:
            why.append("blocks touching - move them apart")
        elif tries >= MAX_MISSES:
            why.append(f"missed it {tries} times - move the block")
        elif any(cv2.intersectConvexConvex(zone, p["outline"].astype(np.float32))[0] > 0 for p in others):
            why.append("too close together - move them apart")
        else:
            got, info = kin.targets_for_pixel(cfg, o["center"])
            if got is None:
                why.append("can't reach " + info)
                continue
            room = min((-cv2.pointPolygonTest(p["outline"].astype(np.float32).reshape(-1, 1, 2),
                                              tuple(map(float, o["middle"])), True) for p in others), default=999)
            if best is None or (-tries, room) > best[0]:
                best = (-tries, room), (o, got, info)
    return (best[1], None) if best else (None, max(set(why), key=why.count))


def near(a, b, pixels=25):
    return max(abs(a[0] - b[0]), abs(a[1] - b[1])) <= pixels


def small_grey(frame):
    return cv2.GaussianBlur(cv2.resize(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (160, 120)), (5, 5), 0)


def changed_share(a, b):
    """Which part of the middle of small picture b looks different from a? 0..1"""
    a, b = a[2:, 28:122] + 1.0, b[2:, 28:122] + 1.0
    b /= np.median(b / a)                       # the camera may change its brightness
    return float(np.mean(np.abs(b - a) > 40))


class Eyes:
    """Reads the camera on its own thread, so hands are seen while the arm is moving too."""

    def __init__(self, cap):
        self.cap = cap
        self.frame, self.n = None, 0
        self.background = None      # picture of the empty table; hands are found against it
        self.average = None         # the same with decimals, to follow slow changes
        self.hand = None            # box of the hand; stays set until CLEAR_S after it left
        self.hand_at = self.moved_at = time.time()
        self.hits = 0
        self.before = []            # small grey pictures of the last frames, to see movement
        self.start = None           # small grey picture from just before a pick
        self.arm_share = 0.0        # the most that changed since then, 0..1
        self.sink = None            # the recorder's function, gets every frame
        self.dead = False           # no more pictures from the camera
        self.stop = threading.Event()
        self.new = threading.Condition()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        try:
            failed = 0
            while not self.stop.is_set() and failed < 30:
                ok, frame = self.cap.read()
                if ok:
                    failed = 0
                    self._look(cv2.resize(frame, (640, 480)))
                else:
                    failed += 1
                    time.sleep(0.03)
        finally:
            with self.new:
                self.dead, self.hand = True, None
                self.new.notify_all()

    def _look(self, frame):
        now = time.time()
        small = small_grey(frame)
        self.before = self.before[-3:] + [small]
        if np.mean(cv2.absdiff(small, self.before[0]) > 20) > 0.004:
            self.moved_at = now
        start = self.start
        if start is not None:
            self.arm_share = max(self.arm_share, changed_share(start, small))
        box = detect.find_hand(frame, self.background) if self.background is not None else None
        self.hits = self.hits + 1 if box else 0
        if self.hits >= 2:                       # twice in a row: not just a blurred picture
            self.hand, self.hand_at = box, now
        elif now - self.hand_at > CLEAR_S:
            self.hand = None
        sink = self.sink
        if sink:
            sink(frame)
        with self.new:
            self.frame, self.n = frame, self.n + 1
            self.new.notify_all()

    def watch_arm(self):
        """Call before a pick. From then on arm_seen() tells whether the arm came into view."""
        with self.new:
            frame = self.frame
        self.arm_share = 0.0
        self.start = small_grey(frame)

    def arm_seen(self):
        self.start = None
        return self.arm_share > ARM_SEEN

    def next(self, seen):
        """Wait for a frame newer than number `seen`. Returns (number, frame), frame None = camera gone."""
        with self.new:
            self.new.wait_for(lambda: self.n > seen or self.dead, timeout=5)
            return (self.n, self.frame) if self.n > seen else (seen, None)

    def learn(self, empty):
        """Start with this picture of the empty table (None = not known yet)."""
        self.average = None if empty is None else empty.astype(np.float32)
        self.background = empty

    def follow(self, frame, where=None):
        """Move the learned table a little towards this frame (where the mask is not 0).

        When the camera changes its brightness or white balance, the WHOLE learned picture
        follows. Otherwise the places left out (around blocks) would keep the old color and
        look like objects themselves."""
        gain = np.median((frame[::4, ::4].astype(np.float32) + 1) / (self.average[::4, ::4] + 1),
                         axis=(0, 1))
        step = gain ** 0.05
        self.average = np.clip(self.average * step, 0, 255).astype(np.float32)
        cv2.accumulateWeighted(np.clip(frame * (step / gain), 0, 255).astype(np.float32),
                               self.average, 0.05, where)
        self.background = self.average.astype(np.uint8)

    def not_a_hand(self):
        """The user says there is no hand: that spot becomes part of the empty table."""
        x, y, w, h = self.hand
        spot = np.zeros(self.frame.shape[:2], np.uint8)
        spot[max(0, y - 12):y + h + 12, max(0, x - 12):x + w + 12] = 1
        self.average[spot > 0] = self.frame[spot > 0]
        self.background = self.average.astype(np.uint8)
        self.hits, self.hand = 0, None

    def quiet(self):
        return time.time() - self.moved_at > QUIET_S

    def close(self):
        self.stop.set()
        self.thread.join(timeout=2)


class Window:
    """The video window and its keys. Also kept alive while the arm moves (see hold())."""
    NAME = "kin_sort"
    footer = True               # the line with the keys at the bottom of the picture

    def __init__(self, eyes, cfg, manual=False):
        self.eyes, self.cfg = eyes, cfg
        self.manual = manual                    # wait for "go" before every pick
        self.paused = self.quit = self.relearn = self.go = False
        self.shown = 0

    # gui.py has its own versions of these three
    def say(self, text):
        print(text)

    def dropped(self, block, bin_name):
        """A pick is finished. Whether the block is really gone is seen in table()."""

    def table(self, places):
        """The hands are away and the blocks lie still: they are at these places."""

    def show(self, view, note):
        if self.paused:
            note = "paused - press p to go on"
        elif self.eyes.hand:
            x, y, w, h = self.eyes.hand
            cv2.rectangle(view, (x, y), (x + w, y + h), (255, 0, 255), 2)
            note = "hand in view - waiting    (no hand? press b)"
        cv2.putText(view, note, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
        cv2.putText(view, note, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        cv2.imshow(self.NAME, view)
        self.keys()

    def keys(self):
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q") or cv2.getWindowProperty(self.NAME, cv2.WND_PROP_VISIBLE) < 1:
            self.quit = True
        elif key == ord("p"):
            self.paused = not self.paused
        elif key == ord("b"):
            self.relearn = True
        elif key == ord("g"):
            self.go = True

    def hold(self):
        """The arm asks this before and during every move: True = stop and wait."""
        if self.eyes.n != self.shown:
            self.shown = self.eyes.n
            self.show(self.eyes.frame.copy(), "quitting after this pick" if self.quit else "sorting...")
            if self.relearn and self.eyes.hand:
                self.relearn = False
                self.eyes.not_a_hand()
        return self.paused or self.eyes.hand is not None


class Recorder:
    """Saves webcam frames while the arm moves, and every move sent, for one pick."""

    def __init__(self, eyes, arm, folder):
        self.eyes, self.arm, self.folder = eyes, arm, folder
        (folder / "frames").mkdir(parents=True, exist_ok=True)
        self.frames, self.moves, self.label = [], [], ""
        self.n = 0
        self.t0 = time.time()

    @property
    def interrupted(self):
        return self.arm.interrupted

    # the arm goes through here so every move is logged with its step name
    def move_many(self, targets, timeout=30.0):
        t = time.time()
        self.arm.move_many(targets, timeout)
        self.moves.append((t - self.t0, time.time() - self.t0, self.label, dict(targets)))

    def move(self, ch, deg, timeout=15.0):
        self.move_many({ch: deg}, timeout)

    def _add(self, frame):
        self.n += 1
        if self.n % 2 == 0:
            t = time.time() - self.t0
            small = cv2.resize(frame, (320, 240))
            self.frames.append((t, small))
            cv2.imwrite(str(self.folder / "frames" / f"{t * 1000:06.0f}ms.jpg"), small)

    def __enter__(self):
        self.eyes.sink = self._add
        return self

    def __exit__(self, *exc):
        time.sleep(0.5)
        self.eyes.sink = None

    def save(self, seen_view, info, error=None):
        def tile(img, text):
            img = cv2.resize(img, (320, 240))
            cv2.rectangle(img, (0, 0), (320, 22), (0, 0, 0), -1)
            cv2.putText(img, text, (5, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
            return img
        tiles = [tile(seen_view.copy(), "0. seen")]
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


def sort_blocks(arm, poses, cfg, eyes, window, vision, record=False):
    """The main loop: look, choose a block, sort it, look again, until window.quit.
    The arm must be at home. Returns 0, or 1 when the camera or the arm stopped working."""
    roi, min_area = vision["roi"], vision["min_area"]
    inside = lambda pixel: kin.inside_area(cfg, pixel)
    seen, still, last = 0, 0, []
    misses = {}                                 # center of a block -> times it was not picked up
    while not window.quit:
        seen, frame = eyes.next(seen)
        if frame is None:
            window.say("camera stopped")
            return 1
        if window.relearn:
            window.relearn = False
            eyes.learn(None)
        if eyes.background is None:
            note = "learning the empty table - hands away"
            if eyes.quiet() and not window.paused:
                empty, why = detect.learn_empty(frame, roi, inside, min_area)
                if empty is None:
                    note = f"{why} - clear the table"
                else:
                    eyes.learn(empty)
                    window.say("empty table learned - put blocks down")
            window.show(detect.draw(frame, [], roi, False, min_area, window.footer), note)
            continue

        objects = detect.detect(frame, roi, eyes.background, min_area)
        # what touches the border of the work area, outside the dotted line, is in a bowl
        here = [o for o in objects if inside(o["center"]) or not o["edge"]]
        if eyes.quiet() and not eyes.hand:      # follow slow changes: light, and bowls that
            free = np.ones((480, 640), np.uint8)    # get filled, emptied and moved
            for o in here:
                x, y, w, h = o["box"]               # but never learn a block or its shadow
                free[max(0, y - 60):y + h + 60, max(0, x - 60):x + w + 60] = 0
            eyes.follow(frame, free)
        ready, note = None, "put blocks down"
        places = [o["center"] for o in here]
        still = still + 1 if here and same_places(last, places) else 0
        last = places
        # big and reaching in from the border: a sleeve or a tool. Big in the middle: blocks touching
        if eyes.hand or any(o["area"] > detect.MAX_BLOCK and o["edge"] for o in objects):
            still, note = 0, "something big in view - waiting"
        elif not here:
            misses = {}
            window.table(places)
        elif still < STILL_FRAMES or not eyes.quiet():
            note = "holding still..."
        else:
            # forget misses where no block is any more: picked after all, or moved
            misses = {c: n for c, n in misses.items() if any(near(c, q) for q in places)}
            window.table(places)
            ready, why = choose(cfg, here, misses)
            count = f"{len(here)} blocks: " if len(here) > 1 else ""
            if ready:
                o, _, (x, y, _) = ready
                note = f"{count}{o['color']} at ({x:.0f}, {y:.0f}) mm" + (" - press g" if window.manual else "")
            else:
                note = count + why
        view = detect.draw(frame, objects, roi, True, min_area, window.footer)
        draw_area(view, cfg)
        if ready:                               # ring = the next one
            cv2.circle(view, ready[0]["middle"], 55, (255, 255, 255), 3)
        window.go = False
        window.show(view, note)
        if not ready or window.quit or window.paused or window.relearn or (window.manual and not window.go):
            continue

        o, (above, grasp), (x, y, z) = ready
        window.say(f"picking {o['color']} object at pixel {o['center']} = ({x:.0f}, {y:.0f}) mm,"
                   f" grab height {z:.1f} mm ...")
        dropped = error = None
        eyes.watch_arm()
        if not record:
            try:
                dropped = cycle(arm, poses, cfg, above, grasp, o["color"], eyes.arm_seen)
            except Exception as e:
                error = e
        else:
            folder = Path(__file__).with_name("recordings") / time.strftime(f"%Y%m%d-%H%M%S_{o['color']}")
            info = (f"{o['color']} object at pixel {list(o['center'])} = x {x:.1f} y {y:.1f} mm, "
                    f"grab height {z:.1f} mm\nabove: {above}\ngrasp: {grasp}")
            with Recorder(eyes, arm, folder) as rec:
                try:
                    dropped = cycle(rec, poses, cfg, above, grasp, o["color"], eyes.arm_seen)
                except Exception as e:
                    error = e
            rec.save(view, info, error)
            window.say(f"  recorded: {folder}")
        if error:
            window.say(f"  stopped: {error}")
            return 1
        if dropped:
            window.say(f"  done: dropped in '{dropped}'")
            window.dropped(o, dropped)
            tries = next((n for c, n in misses.items() if near(c, o["center"])), 0)
            misses = {c: n for c, n in misses.items() if not near(c, o["center"])}
            misses[o["center"]] = tries + 1     # forgotten as soon as this place is seen empty
        else:
            window.say("  interrupted before the grab: looking again")
        still, last, seen = 0, [], eyes.n
    return 0


def main(argv):
    manual = "--manual" in argv                     # --auto is the normal way now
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
    print(__doc__)
    vision = detect.load_settings()                 # the work-area box set in detect.py
    cap, index = detect.open_table_camera(index, vision["roi"])
    if cap is None:
        print("No camera sees the white table, so the arm stays where it is. Check that the webcam is\n"
              "plugged in and looks at the table, the light is on, and no other program uses the camera.")
        return 1
    try:
        arm = Arm()
    except Exception as e:
        cap.release()
        print(f"Cannot open {armlib.PORT}: {e}\nClose other scripts and retry.")
        return 1
    print("Arm moving to home - keep clear.")
    if not arm.can_pause:
        print("Note: the Uno has the older servo_control.ino. With a hand in view the arm first finishes\n"
              "the move it is doing (up to 3 s). Upload servo_control.ino again to make it stop at once.")
    eyes = None
    try:
        sortlib.carry(arm, poses, "home")
        eyes = Eyes(cap)
        window = Window(eyes, cfg, manual)
        arm.hold = window.hold
        return sort_blocks(arm, poses, cfg, eyes, window, vision, record)
    finally:
        arm.hold = None
        if eyes:
            eyes.close()
        arm.close()
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
