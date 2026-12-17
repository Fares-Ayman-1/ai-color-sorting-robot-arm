"""Arm library + small command line (Uno running servo_control.ino).

Use from Python (e.g. the sorting program):
    from arm import Arm
    with Arm() as arm:
        arm.go("home")
        arm.move(4, 120)          # channel 4 to 120 degrees

Command line (close arm_control.py / any other script first, they lock COM6):
    python arm.py list                  list saved poses
    python arm.py show <pose>           print one pose
    python arm.py go <pose>             move the arm to a saved pose
    python arm.py set <channel> <deg>   move one servo
    python arm.py delete <pose>

Poses live in poses.json next to this file: {"home": {"0": 90, "1": 90, ...}}.
Record them with arm_control.py (press P).
"""
import json
import sys
import time
from pathlib import Path

import serial

PORT = "COM6"
CHANNELS = [0, 1, 2, 4, 7, 8]                    # the servos you actually have (8 = gripper)
GRIPPER = 8
POSES_FILE = Path(__file__).with_name("poses.json")


def load_poses():
    if POSES_FILE.exists():
        return json.loads(POSES_FILE.read_text(encoding="utf-8"))
    return {}


def save_poses(poses):
    POSES_FILE.write_text(json.dumps(poses, indent=2), encoding="utf-8")


class Arm:
    def __init__(self, port=PORT):
        self.ser = serial.Serial(port, 9600, timeout=0.2)
        time.sleep(2.2)                          # opening the port resets the Uno
        self.ser.reset_input_buffer()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def close(self):
        self.ser.close()

    def move(self, channel, degrees, timeout=15.0):
        """Move one servo and wait until the Uno says it arrived."""
        degrees = max(0, min(180, int(round(degrees))))
        self.ser.write(f"{channel} {degrees}\n".encode())
        end = time.time() + timeout
        while time.time() < end:
            if self.ser.readline().startswith(b"ch "):
                return
        raise TimeoutError(f"no reply from the Uno for channel {channel}")

    def move_many(self, targets, timeout=30.0):
        """Move several servos TOGETHER: they speed up gently, arrive at the same moment
        and slow down gently. targets = {channel: degrees}. Waits until the Uno is done."""
        targets = {int(c): max(0, min(180, int(round(d)))) for c, d in targets.items()}
        if not targets:
            return
        cmd = "m " + " ".join(f"{c} {d}" for c, d in targets.items())
        self.ser.write((cmd + "\n").encode())
        end = time.time() + timeout
        while time.time() < end:
            line = self.ser.readline()
            if line.startswith(b"moved"):
                return
            if line.startswith((b"?", b"usage")):
                raise RuntimeError(f"the Uno did not understand {cmd!r}: "
                                   f"{line.decode(errors='replace').strip()} - upload servo_control.ino again")
        raise TimeoutError(f"no reply from the Uno for {cmd!r}")

    def go(self, name, poses=None):
        """Move to a saved pose, all servos together and smoothly."""
        poses = poses if poses is not None else load_poses()
        if name not in poses:
            raise KeyError(f"no pose called {name!r}; saved: {', '.join(poses) or 'none'}")
        self.move_many({int(c): a for c, a in poses[name].items()})


def main(argv):
    if not argv or argv[0] in ("-h", "--help", "help"):
        print(__doc__)
        return
    cmd, args = argv[0], argv[1:]
    poses = load_poses()
    if cmd == "list":
        for name, p in poses.items():
            print(f"{name:15s} " + "  ".join(f"ch{c}={a}" for c, a in p.items()))
        if not poses:
            print("no poses saved yet (press P in arm_control.py)")
    elif cmd == "show" and args:
        print(json.dumps(poses.get(args[0], {}), indent=2))
    elif cmd == "delete" and args:
        if poses.pop(args[0], None) is not None:
            save_poses(poses)
            print("deleted", args[0])
        else:
            print("no such pose")
    elif cmd == "go" and args:
        if args[0] not in poses:
            print(f"no pose called {args[0]!r}; saved: {', '.join(poses) or 'none'}")
            return
        with Arm() as arm:
            arm.go(args[0], poses)
        print("done")
    elif cmd == "set" and len(args) == 2:
        with Arm() as arm:
            arm.move(int(args[0]), int(args[1]))
        print("done")
    else:
        print(__doc__)


if __name__ == "__main__":
    try:
        main(sys.argv[1:])
    except serial.SerialException as e:
        print(f"Cannot open {PORT}: {e}\nClose arm_control.py / the Serial Monitor / other scripts and retry.")
