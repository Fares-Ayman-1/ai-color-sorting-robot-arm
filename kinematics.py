"""Arm kinematics: forward (angles -> gripper position), inverse (position -> angles),
and the camera -> table mapping. All numbers live in kinematics.json (made by
kin_calibrate.py).

Frame, seen from above: origin = middle of the base, on the table.
    x = the base's 0 direction ("forward"), y = to the left, z = up.  Millimetres.

Joint angles (real degrees, not servo numbers):
    base      direction of the arm: 0 = forward, +90 = a quarter turn left
    shoulder  upper arm above level: 0 = level, 90 = straight up
    elbow     forearm vs upper arm:  0 = straight line, -90 = bent DOWN at a right angle
    wrist     gripper vs forearm:    0 = straight line, -90 = bent DOWN at a right angle
              (wrist PITCH, channel 7, keys J/L)
    pitch = shoulder + elbow + wrist = direction of the gripper; -90 = pointing straight down
Not part of the chain: wrist_roll (channel 4, keys S/W) turns the gripper around its own
axis. Inverse kinematics never computes it; every move holds it at wrist_roll.deg.

Lengths (mm), measured axis to axis:
    base_height      table -> shoulder axis
    shoulder_offset  base axis -> shoulder axis, horizontally (0 if the shoulder sits on the base axis)
    upper_arm        shoulder axis -> elbow axis
    forearm          elbow axis -> wrist axis
    gripper          wrist axis -> middle of the fingertips (where the object is held)

Servo number <-> real angle: each joint has two reference poses, saved as
    [[servo_a, angle_a], [servo_b, angle_b]]  and a straight line through them.
Because the camera is calibrated with the arm's own forward kinematics, small errors in
these references mostly cancel out: inverse kinematics undoes exactly what forward did.

Self-test (no arm, no camera):  python kinematics.py
"""
import json
import math
from pathlib import Path

import numpy as np

FILE = Path(__file__).with_name("kinematics.json")
JOINT_NAMES = ["base", "shoulder", "elbow", "wrist"]
LENGTH_NAMES = ["base_height", "shoulder_offset", "upper_arm", "forearm", "gripper"]
DEFAULT = {
    "lengths": {},
    "joints": {"base": {"ch": 0, "refs": []}, "shoulder": {"ch": 1, "refs": []},
               "elbow": {"ch": 2, "refs": []}, "wrist": {"ch": 7, "refs": []}},   # wrist = PITCH servo
    "wrist_roll": {"ch": 4, "deg": 180},    # gripper twist, NOT in the chain: held at this angle
    "gripper": {"ch": 8, "open": None, "closed": None},
    "camera": {"index": 0, "points": [], "H": None, "grasp_z": None},
    "above_mm": 60,                         # how high above the object to stop before going down
    "pitches": [-90, -85, -80, -75, -70, -65, -60, -55, -50, -45],   # gripper tilt to try, best first
}


# ------------------------------------------------------------------ file

def load():
    cfg = json.loads(json.dumps(DEFAULT))
    if FILE.exists():
        saved = json.loads(FILE.read_text(encoding="utf-8"))
        for k, v in saved.items():
            if isinstance(v, dict) and isinstance(cfg.get(k), dict):
                cfg[k].update(v)
            else:
                cfg[k] = v
    cfg.pop("roll", None)       # old name, saved with the wrong channel (7) before 2026-12-17
    return cfg


def save(cfg):
    FILE.write_text(json.dumps(cfg, indent=2), encoding="utf-8")


def missing(cfg, need_camera=True):
    """What is still to be calibrated (empty list = ready)."""
    chain = [cfg["joints"][n]["ch"] for n in JOINT_NAMES]
    if cfg["wrist_roll"]["ch"] in chain or len(set(chain)) < len(chain):
        return ["channel mix-up: each joint and wrist_roll need their own channel"]
    out = [f"length '{n}'" for n in LENGTH_NAMES if cfg["lengths"].get(n) is None]
    out += [f"{n} references (2 needed)" for n in JOINT_NAMES if len(cfg["joints"][n]["refs"]) < 2]
    if need_camera:
        if cfg["camera"]["H"] is None:
            out.append("camera points (4 or more)")
        if cfg["gripper"]["open"] is None or cfg["gripper"]["closed"] is None:
            out.append("gripper open / closed angles")
    return out


# ------------------------------------------------------------------ servo <-> joint

def servo_to_joint(cfg, name, servo):
    (sa, ja), (sb, jb) = cfg["joints"][name]["refs"][:2]
    return ja + (servo - sa) * (jb - ja) / (sb - sa)


def joint_to_servo(cfg, name, angle):
    (sa, ja), (sb, jb) = cfg["joints"][name]["refs"][:2]
    return sa + (angle - ja) * (sb - sa) / (jb - ja)


# ------------------------------------------------------------------ forward

def fk_angles(L, base, shoulder, elbow, wrist):
    """Real joint angles (deg) -> gripper point (x, y, z) mm, pitch deg, elbow height mm."""
    t1 = math.radians(shoulder)
    t12 = t1 + math.radians(elbow)
    t123 = t12 + math.radians(wrist)
    r = L["shoulder_offset"] + L["upper_arm"] * math.cos(t1)
    z = L["base_height"] + L["upper_arm"] * math.sin(t1)
    z_elbow = z
    r += L["forearm"] * math.cos(t12)
    z += L["forearm"] * math.sin(t12)
    r += L["gripper"] * math.cos(t123)
    z += L["gripper"] * math.sin(t123)
    b = math.radians(base)
    return (r * math.cos(b), r * math.sin(b), z), math.degrees(t123), z_elbow


def fk(cfg, servos):
    """Servo numbers {channel: deg} -> gripper point (x, y, z) in mm."""
    a = {n: servo_to_joint(cfg, n, servos[cfg["joints"][n]["ch"]]) for n in JOINT_NAMES}
    return fk_angles(cfg["lengths"], a["base"], a["shoulder"], a["elbow"], a["wrist"])[0]


# ------------------------------------------------------------------ inverse

def ik_angles(L, x, y, z, pitch):
    """Gripper point + pitch -> real joint angles (deg), elbow above the wrist. None if out of reach."""
    base = math.degrees(math.atan2(y, x))
    r = math.hypot(x, y)
    p = math.radians(pitch)
    rw = r - L["gripper"] * math.cos(p)               # wrist axis
    zw = z - L["gripper"] * math.sin(p)
    dx, dz = rw - L["shoulder_offset"], zw - L["base_height"]
    a, b = L["upper_arm"], L["forearm"]
    c = (dx * dx + dz * dz - a * a - b * b) / (2 * a * b)
    if abs(c) > 1:
        return None                                   # too far or too close
    t2 = -math.acos(c)                                # forearm bends down
    t1 = math.atan2(dz, dx) - math.atan2(b * math.sin(t2), a + b * math.cos(t2))
    t3 = p - t1 - t2
    return base, math.degrees(t1), math.degrees(t2), math.degrees(t3)


def ik(cfg, x, y, z):
    """Gripper point (mm) -> servo numbers {channel: deg} with the gripper as close to
    straight down as the servos allow. Returns (servos, pitch) or (None, reason)."""
    L = cfg["lengths"]
    reason = "out of reach"
    for pitch in cfg["pitches"]:
        sol = ik_angles(L, x, y, z, pitch)
        if sol is None:
            continue
        if fk_angles(L, *sol)[2] < 15:                # elbow would scrape the table
            reason = "elbow too low"
            continue
        servos = {}
        for name, angle in zip(JOINT_NAMES, sol):
            s = joint_to_servo(cfg, name, angle)
            if not -0.5 <= s <= 180.5:
                reason = f"{name} servo would need {s:.0f} (range 0..180)"
                break
            servos[cfg["joints"][name]["ch"]] = int(round(min(180, max(0, s))))
        else:
            servos[cfg["wrist_roll"]["ch"]] = cfg["wrist_roll"]["deg"]   # held, not solved
            return servos, pitch
    return None, reason


# ------------------------------------------------------------------ camera

def fit_camera(points):
    """points: [{"pixel": [u, v], "xyz": [x, y, z]}, ...] -> (H, residual_mm_per_point, grasp_z)."""
    import cv2
    if len(points) < 4:
        return None, [], None
    px = np.array([p["pixel"] for p in points], np.float32)
    xy = np.array([p["xyz"][:2] for p in points], np.float32)
    if cv2.contourArea(cv2.convexHull(px)) < 2000:   # points nearly in a line
        return None, [], None
    H, _ = cv2.findHomography(px, xy, 0)
    if H is None:
        return None, [], None
    back = cv2.perspectiveTransform(px[None], H)[0]
    res = [float(np.hypot(*(b - t))) for b, t in zip(back, xy)]
    grasp_z = float(np.median([p["xyz"][2] for p in points]))
    return H.tolist(), res, grasp_z


def pixel_to_xy(cfg, pixel):
    import cv2
    H = np.array(cfg["camera"]["H"], np.float64)
    p = cv2.perspectiveTransform(np.array([[pixel]], np.float64), H)[0][0]
    return float(p[0]), float(p[1])


# Outline of the OPEN gripper around a block, seen by the camera: measured in 28 recorded picks,
# plus 6 pixels. (along the fingers, away from the arm's base), pixels from the block's middle.
GRIPPER = [(121, -43), (88, 13), (-50, 8), (-112, -34), (-136, -77), (67, -81), (107, -74)]


def gripper_zone(cfg, pixel, middle, outline=GRIPPER):
    """Corners (pixels) of the space the open gripper needs to come down on the block at `pixel`.
    middle = the middle of the block itself. The zone turns with the arm."""
    import cv2
    x, y = pixel_to_xy(cfg, pixel)
    back_H = np.linalg.inv(np.array(cfg["camera"]["H"], np.float64))
    r = math.hypot(x, y) or 1.0
    further = np.array([[[x * (r + 10) / r, y * (r + 10) / r]]])
    d = cv2.perspectiveTransform(further, back_H)[0][0] - np.array(pixel, float)
    d /= np.hypot(*d) or 1.0                         # away from the base, as the camera sees it
    s = np.array([-d[1], d[0]])                      # along the fingers
    return np.array([np.array(middle, float) + a * s + b * d for a, b in outline], np.float32)


def inside_area(cfg, pixel, margin=40):
    """Is the pixel inside (or within margin px of) the area covered by the camera points?"""
    import cv2
    pts = np.array([p["pixel"] for p in cfg["camera"]["points"]], np.float32)
    if len(pts) < 3:
        return False
    hull = cv2.convexHull(pts)
    return cv2.pointPolygonTest(hull, (float(pixel[0]), float(pixel[1])), True) >= -margin


def fit_grasp_height(points):
    """Grab height as a straight line over reach: z = z0 + slope * reach.

    The object always sits on the table, but the model's small errors (lengths, eyeballed
    poses) make the taught grab points look higher the further the arm reaches. Following
    that trend makes inverse kinematics give back the poses you taught by hand.
    Returns {"z0", "slope", "r_min", "r_max"} or None (then one height is used)."""
    pts = [p for p in points if p.get("xyz")]
    if len(pts) < 2:
        return None
    r = np.array([math.hypot(p["xyz"][0], p["xyz"][1]) for p in pts])
    z = np.array([p["xyz"][2] for p in pts])
    if r.max() - r.min() < 30:                       # all at about the same reach: no trend
        return None
    slope, z0 = np.polyfit(r, z, 1)
    return {"z0": float(z0), "slope": float(slope), "r_min": float(r.min()), "r_max": float(r.max())}


def grasp_z_at(cfg, x, y):
    """Height (model mm) to grab an object lying on the table at (x, y)."""
    fit = fit_grasp_height(cfg["camera"]["points"])
    if fit is None:
        return cfg["camera"]["grasp_z"]
    r = min(max(math.hypot(x, y), fit["r_min"] - 20), fit["r_max"] + 20)   # no wild guesses outside
    return fit["z0"] + fit["slope"] * r


def targets_for_pixel(cfg, pixel):
    """Camera pixel -> ((above_servos, grasp_servos), (x, y, z)) or (None, reason)."""
    x, y = pixel_to_xy(cfg, pixel)
    z = grasp_z_at(cfg, x, y)
    grasp, info = ik(cfg, x, y, z)
    if grasp is None:
        return None, f"({x:.0f}, {y:.0f}) mm: {info}"
    above, info = ik(cfg, x, y, z + cfg["above_mm"])
    if above is None:
        return None, f"above ({x:.0f}, {y:.0f}) mm: {info}"
    return (above, grasp), (x, y, z)


# ------------------------------------------------------------------ self-test

def _selftest():
    import random
    cfg = load()
    cfg["lengths"] = {"base_height": 90, "shoulder_offset": 10, "upper_arm": 105, "forearm": 100, "gripper": 120}
    # made-up servo mappings with different scales and signs
    cfg["joints"] = {"base": {"ch": 0, "refs": [[90, 0], [172, 90]]},
                     "shoulder": {"ch": 1, "refs": [[168, 90], [80, 0]]},
                     "elbow": {"ch": 2, "refs": [[100, 0], [180, -90]]},
                     "wrist": {"ch": 7, "refs": [[90, 0], [170, -90]]}}
    random.seed(1)
    worst, n, misses = 0.0, 0, 0
    for _ in range(2000):
        x, y, z = random.uniform(60, 260), random.uniform(-150, 150), random.uniform(10, 80)
        servos, pitch = ik(cfg, x, y, z)
        if servos is None:
            misses += 1
            continue
        # servos are rounded to whole numbers, so compare against unrounded angles too
        sol = ik_angles(cfg["lengths"], x, y, z, pitch)
        back = fk_angles(cfg["lengths"], *sol)[0]
        worst = max(worst, math.dist(back, (x, y, z)))
        n += 1
    print(f"IK -> FK round trip: {n} reachable points, worst error {worst:.6f} mm, {misses} out of reach")
    # rounding to whole servo numbers: how far does the gripper move?
    servos, _ = ik(cfg, 180, 40, 30)
    print("example (180, 40, 30) mm ->", servos, "-> FK", tuple(round(v, 1) for v in fk(cfg, servos)))
    # camera fit with a made-up perspective view
    import cv2
    true_H = np.array([[0.9, 0.05, -150], [-0.03, -0.95, 260], [0.0002, 0.0001, 1.0]])
    pts = []
    for u, v in [(100, 80), (540, 90), (560, 400), (90, 410), (320, 240), (320, 100)]:
        xy = cv2.perspectiveTransform(np.array([[[u, v]]], np.float64), true_H)[0][0]
        pts.append({"pixel": [u, v], "xyz": [float(xy[0]) + random.uniform(-2, 2),
                                             float(xy[1]) + random.uniform(-2, 2), 30.0]})
    H, res, gz = fit_camera(pts)
    print("camera fit with +-2 mm noise: residuals", [round(r, 1) for r in res], "mm, grasp z", gz)


if __name__ == "__main__":
    _selftest()
