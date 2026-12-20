"""A pretend table, camera and arm for  python gui.py --demo  (nothing real moves).

The camera picture is drawn, but everything after it is the real thing: detect.py looks for
the blocks, kinematics.py computes the angles with your calibration, kin_sort.py sorts.
"""
import math
import threading
import time

import cv2
import numpy as np

import detect
import kinematics as kin
from arm import GRIPPER

PAINT = {"red": (45, 45, 215), "green": (70, 165, 50), "yellow": (40, 205, 240), "other": (200, 110, 40)}
SIDE = 70                           # a block in the picture, in pixels
MS_PER_DEGREE = 28                  # the speed of the real arm


class World:
    """The table with its bowls and blocks, the arm above it, and maybe your hand."""

    def __init__(self, speed=1.0):
        self.speed = speed
        self.lock = threading.RLock()
        self.blocks = []                        # [{"color", "at": (x, y), "turn": degrees}]
        self.held = None                        # the block in the gripper
        self.hand_in = False
        self.servos = None

    def open(self, cfg, vision, robot):
        """What gui.py calls on Connect: returns (camera, arm)."""
        self.cfg = cfg
        self.back_H = np.linalg.inv(np.array(cfg["camera"]["H"], np.float64))
        self.home = {int(c): a for c, a in robot.poses["home"].items()}
        with self.lock:
            self.servos = dict(self.servos or self.home)
        grain = np.random.default_rng(1).integers(-3, 4, (480, 640, 1))
        self.table = np.clip(np.full((480, 640, 3), (222, 226, 228)) + grain, 0, 255).astype(np.uint8)
        self.bowls = {}
        for name in ("red", "green", "yellow", "other"):
            x, y = self.tip({int(c): a for c, a in robot.poses[name].items()})
            self.bowls[name] = int(np.clip(x, 40, 600)), int(np.clip(y, 40, 440))
            cv2.circle(self.table, self.bowls[name], 52, (205, 208, 210), -1, cv2.LINE_AA)
            cv2.circle(self.table, self.bowls[name], 52, (165, 168, 172), 3, cv2.LINE_AA)
        if not self.blocks:
            self.block("red", 235, 120)
            self.block("green", 390, 220)
            self.block("yellow", 235, 345)
        return DemoCamera(self), DemoArm(self)

    # -------------------------------------------------------- the buttons of the demo

    def block(self, color, x, y):
        """Put a block down at this pixel, or take away the one that is there."""
        with self.lock:
            here = [b for b in self.blocks if math.dist(b["at"], (x, y)) < SIDE / 2]
            if here:
                self.blocks = [b for b in self.blocks if b not in here]
            elif color in PAINT:
                self.blocks.append({"color": color, "at": (float(x), float(y)), "turn": (x * 7 + y * 3) % 40 - 20})

    def hand(self, on):
        self.hand_in = bool(on)

    def clear(self):
        with self.lock:
            self.blocks = []

    # -------------------------------------------------------- where things are in the picture

    def pixel(self, r, base, z):
        """Table direction `base` (degrees), reach r and height z (mm) -> pixel. Higher things
        are drawn nearer to the base, so the folded arm is out of the picture, as in real life."""
        a = math.radians(base)
        x, y = r * math.cos(a), r * math.sin(a)
        shrink = max(0.05, 1 - max(0, z - kin.grasp_z_at(self.cfg, x, y)) / 420)
        p = cv2.perspectiveTransform(np.array([[[x * shrink, y * shrink]]]), self.back_H)[0][0]
        return p[0] - detect.SHADOW_SHIFT[0], p[1] - detect.SHADOW_SHIFT[1]

    def joints(self, servos):
        """Pixels of the elbow, the wrist and the fingertips."""
        L, j = self.cfg["lengths"], self.cfg["joints"]
        a = {n: kin.servo_to_joint(self.cfg, n, servos[j[n]["ch"]]) for n in kin.JOINT_NAMES}
        r, z, tilt, out = L["shoulder_offset"], L["base_height"], 0, []
        for name, length in (("shoulder", "upper_arm"), ("elbow", "forearm"), ("wrist", "gripper")):
            tilt += a[name]
            r += L[length] * math.cos(math.radians(tilt))
            z += L[length] * math.sin(math.radians(tilt))
            out.append(self.pixel(r, a["base"], z))
        return out, z

    def tip(self, servos):
        return self.joints(servos)[0][-1]

    # -------------------------------------------------------- the gripper

    def grip(self, before, after):
        """The gripper moved: take the block between the fingers, or let it go."""
        half = (self.cfg["gripper"]["open"] + self.cfg["gripper"]["closed"]) / 2
        opening = self.cfg["gripper"]["open"] > half
        closed = lambda deg: (deg < half) == opening
        (*_, tip), z = self.joints(self.servos)
        if closed(after) and not closed(before) and z < 60:
            self.held = next((b for b in self.blocks if math.dist(b["at"], tip) < 25), None)
        elif closed(before) and not closed(after) and self.held:
            bowl = min(self.bowls.values(), key=lambda b: math.dist(b, tip))
            if math.dist(bowl, tip) < 150:
                self.blocks.remove(self.held)
            self.held = None

    # -------------------------------------------------------- the picture

    def draw(self):
        view = self.table.copy()
        with self.lock:
            points, _ = self.joints(self.servos)
            if self.held:
                self.held["at"] = points[-1]
            for b in self.blocks:
                box = cv2.boxPoints((b["at"], (SIDE, SIDE), b["turn"]))
                shade = view.copy()
                cv2.fillConvexPoly(shade, (box + (-16, 9)).astype(np.int32), (135, 137, 139), cv2.LINE_AA)
                view = cv2.addWeighted(shade, 0.8, view, 0.2, 0)
                paint = PAINT[b["color"]]
                cv2.fillConvexPoly(view, box.astype(np.int32), tuple(int(c * 0.85) for c in paint), cv2.LINE_AA)
                top = cv2.boxPoints((b["at"], (SIDE - 10, SIDE - 10), b["turn"]))
                cv2.fillConvexPoly(view, top.astype(np.int32), paint, cv2.LINE_AA)
            self._draw_arm(view, points)
            if self.hand_in:
                cv2.line(view, (300, 480), (290, 380), (140, 170, 215), 90, cv2.LINE_AA)
                cv2.ellipse(view, (285, 340), (62, 80), 0, 0, 360, (140, 170, 215), -1, cv2.LINE_AA)
        return view

    def _draw_arm(self, view, points):
        elbow, wrist, tip = [np.array(p) for p in points]
        base = np.array(self.pixel(0, 0, 0))
        whole = lambda p: tuple(int(v) for v in np.clip(p, -3000, 3000))
        dark, light = (52, 46, 44), (96, 88, 84)
        for a, b, thick in ((base, elbow, 46), (elbow, wrist, 38), (wrist, tip, 26)):
            cv2.line(view, whole(a), whole(b), dark, thick, cv2.LINE_AA)
            cv2.circle(view, whole(b), thick // 2 - 5, light, -1, cv2.LINE_AA)
        out = tip - base
        side = np.array([-out[1], out[0]]) / (np.hypot(*out) or 1)
        g = self.cfg["gripper"]
        share = (self.servos[GRIPPER] - g["closed"]) / (g["open"] - g["closed"])
        gap = 42 + 38 * min(1.2, max(0, share))
        cv2.line(view, whole(tip - side * gap), whole(tip + side * gap), dark, 12, cv2.LINE_AA)
        for s in (-1, 1):
            cv2.line(view, whole(tip + side * gap * s - out / np.hypot(*out) * 18),
                     whole(tip + side * gap * s + out / np.hypot(*out) * 18), light, 14, cv2.LINE_AA)


class DemoCamera:
    def __init__(self, world):
        self.world, self.next_at = world, time.time()

    def read(self):
        self.next_at = max(self.next_at + 0.04, time.time())        # 25 pictures a second
        time.sleep(max(0, self.next_at - time.time()))
        return True, self.world.draw()

    def release(self):
        pass


class DemoArm:
    """Moves like servo_control.ino: all together, gentle start and stop, can pause anywhere."""
    can_pause = True

    def __init__(self, world):
        self.world, self.hold, self.interrupted = world, None, 0

    def positions(self):
        return {c: int(round(a)) for c, a in self.world.servos.items()}

    def move_many(self, targets, timeout=30.0):
        world = self.world
        targets = {int(c): max(0, min(180, d)) for c, d in targets.items()}
        start = {c: world.servos[c] for c in targets}
        T = max(0.25, max(abs(targets[c] - start[c]) for c in targets) * MS_PER_DEGREE / 1000) / world.speed
        done, rate, stopped, last = 0.0, 1.0, False, time.time()
        while done < T:
            if self.hold and self.hold() != stopped:
                stopped = not stopped
                self.interrupted += stopped
            time.sleep(0.01)
            now = time.time()
            dt, last = now - last, now
            rate = min(1.0, max(0.0, rate + (-dt if stopped else dt) / 0.2))
            done += dt * rate
            p = 0.5 - 0.5 * math.cos(math.pi * min(1, done / T))
            with world.lock:
                for c in targets:
                    world.servos[c] = start[c] + (targets[c] - start[c]) * p
        if GRIPPER in targets:
            with world.lock:
                world.grip(start[GRIPPER], targets[GRIPPER])

    def close(self):
        pass
