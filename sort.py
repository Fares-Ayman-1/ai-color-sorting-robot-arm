"""Sorting routine: pick an object and drop it in the bin for its color.

Needs these saved poses (record them with arm_control.py --record ...):
    home  red  green  yellow  other      (rest position and the four bins)
    pick_above  pick                     (above the object, and gripping it)
Gripper open/close angles are taken from the poses:
    open  = gripper angle saved in  pick_above
    close = gripper angle saved in  pick

Run (close other scripts first, they lock COM6):
    python sort.py red              sort one red object (-> red bin)
    python sort.py blue             any other color goes to the other bin
    python sort.py red green blue   sort several objects in a row
    python sort.py --dry red        print the steps only, no movement

From another program (e.g. the camera/YOLO code):
    from arm import Arm, load_poses
    from sort import sort_object
    with Arm() as arm:
        sort_object(arm, load_poses(), "red")

Sequence for one object:
    home -> open gripper -> pick_above -> pick -> close gripper -> pick_above
         -> shoulder up -> turn -> reach -> shoulder down onto red / green / yellow / other
         -> open gripper -> shoulder up -> home
"""
import sys
import time

import arm as armlib
from arm import Arm, load_poses

REQUIRED = ["home", "red", "green", "yellow", "other", "pick_above", "pick"]
BINS = {"red", "green", "yellow"}      # anything else goes to "other"
BASE = 0                   # channel of the base (turning) servo
SHOULDER = 1               # channel of the servo that raises / lowers the whole arm
GRIP_SETTLE = 0.3          # seconds to let the gripper settle after opening/closing


def check_poses(poses):
    """Return a list of problems (empty = ready to sort)."""
    problems = [f"missing pose '{n}'" for n in REQUIRED if n not in poses]
    for n in ("pick_above", "pick"):
        if n in poses and str(armlib.GRIPPER) not in poses[n]:
            problems.append(f"pose '{n}' has no gripper angle (channel {armlib.GRIPPER})")
    grip = str(armlib.GRIPPER)
    if all(n in poses and grip in poses[n] for n in ("pick_above", "pick")):
        if poses["pick_above"][grip] == poses["pick"][grip]:
            problems.append("gripper angle is the same in 'pick_above' (open) and 'pick' (closed)")
    return problems


def go(arm, poses, name):
    """Move the arm joints (not the gripper) to a saved pose, all together and smoothly."""
    arm.move_many({int(c): a for c, a in poses[name].items() if int(c) != armlib.GRIPPER})


def carry(arm, poses, name):
    """Go to a saved pose over the top, in three smooth moves:
    1. shoulder up   2. turn + elbow + wrist together, while high   3. shoulder down.

    The shoulder raises and lowers the whole arm. Lowering it first and reaching afterwards
    sweeps the gripper sideways at table height and knocks the bins over (seen on video,
    twice), so the shoulder goes up first and comes down last, onto the target from above.
    """
    carry_joints(arm, {int(c): a for c, a in poses["home"].items()},
                 {int(c): a for c, a in poses[name].items()})


def carry_joints(arm, home, target):
    """Same as carry(), for any target {channel: deg} (e.g. computed by inverse kinematics)."""
    if SHOULDER in home:
        arm.move_many({SHOULDER: home[SHOULDER]})                       # lift
    arm.move_many({c: a for c, a in target.items()
                   if c not in (SHOULDER, armlib.GRIPPER)})             # turn and reach, high
    if SHOULDER in target:
        arm.move_many({SHOULDER: target[SHOULDER]})                     # come down from above


def sort_object(arm, poses, color):
    """Pick the object at the pick position and drop it by color. Returns the drop pose used."""
    problems = check_poses(poses)
    if problems:
        raise ValueError("cannot sort: " + "; ".join(problems))
    open_ = poses["pick_above"][str(armlib.GRIPPER)]
    close_ = poses["pick"][str(armlib.GRIPPER)]
    color = str(color).lower()
    drop = color if color in BINS else "other"

    go(arm, poses, "home")
    arm.move_many({armlib.GRIPPER: open_})
    go(arm, poses, "pick_above")
    go(arm, poses, "pick")
    arm.move_many({armlib.GRIPPER: close_})
    time.sleep(GRIP_SETTLE)
    go(arm, poses, "pick_above")
    carry(arm, poses, drop)
    arm.move_many({armlib.GRIPPER: open_})
    time.sleep(GRIP_SETTLE)
    carry(arm, poses, "home")
    return drop


class DryArm:
    """Stands in for the real arm: prints each move instead of sending it."""
    def move(self, ch, deg, timeout=15.0):
        print(f"  move channel {ch} -> {int(round(deg))}")
    def move_many(self, targets, timeout=30.0):
        print("  move together: " + "  ".join(f"ch{c}->{int(round(d))}" for c, d in targets.items()))
    def close(self):
        pass
    def __enter__(self):
        return self
    def __exit__(self, *exc):
        pass


def main(argv):
    dry = "--dry" in argv
    colors = [a for a in argv if not a.startswith("--")]
    if not colors or "-h" in argv or "--help" in argv:
        print(__doc__)
        return 0
    poses = load_poses()
    problems = check_poses(poses)
    if problems:
        print("Not ready to sort:")
        for p in problems:
            print("  -", p)
        print("Record the poses first:\n  python arm_control.py --record " + " ".join(REQUIRED))
        return 1
    with (DryArm() if dry else Arm()) as arm:
        for i, color in enumerate(colors, 1):
            print(f"[{i}/{len(colors)}] sorting {color} object")
            drop = sort_object(arm, poses, color)
            print(f"  placed at {drop}")
    print("done")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main(sys.argv[1:]))
    except KeyboardInterrupt:
        print("\nstopped")
    except Exception as e:           # serial errors, timeouts, ...
        print(f"error: {e}")
        sys.exit(1)
