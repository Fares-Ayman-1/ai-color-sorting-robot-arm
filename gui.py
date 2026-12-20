"""Control panel for the sorting arm, in your web browser.

Run (close kin_sort.py, arm_control.py and the other scripts first):
    python gui.py             the real arm
    python gui.py --demo      a pretend table and arm: no camera, no Arduino needed
    add a camera number to try that camera first, --no-browser to open the page yourself

The page opens by itself: http://localhost:8770  (only this computer can open it).
It uses the same code as kin_sort.py to see, choose and sort the blocks.

After you press Connect the arm goes home by itself, after a countdown of 3 seconds: keep clear.
STOP (or the Space key) makes the arm slow down and stand still until you press Go on.
If the page is closed while the arm works, the arm stops too.
The switch of the power strip is the real emergency stop.
To end the program: press Ctrl+C in this window.
"""
import json
import queue
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2

import arm as armlib
import detect
import kin_sort
import kinematics as kin
import sort as sortlib

PORT = 8770
PAGE = Path(__file__).with_name("gui.html")
PLACES = ["home", "red", "green", "yellow", "other"]        # poses with a button on the page
NOBODY_S = 3.0                                              # page closed this long: stop the arm
COUNTDOWN_S = 3.0                                           # time to take your hands away before it goes home
JUMP_S = 0.7                                                # a servo at an unknown place needs this long to arrive


class Stopped(Exception):
    """The user disconnected while the arm was moving."""


class WatchedArm:
    """The arm, plus what the page wants to know: the step it is doing and the servo angles."""

    def __init__(self, arm, angles):
        self.arm, self.angles = arm, angles
        self.label = ""                         # cycle() in kin_sort.py writes its step here

    @property
    def interrupted(self):
        return self.arm.interrupted

    def move_many(self, targets, timeout=30.0):
        self.arm.move_many(targets, timeout)
        self.angles.update({int(c): int(round(d)) for c, d in targets.items()})


class Screen(kin_sort.Window):
    """Takes the place of kin_sort's video window: pictures go to the page, keys come from it."""
    footer = False

    def __init__(self, robot, eyes, cfg):
        super().__init__(eyes, cfg)
        self.robot = robot
        self.pick = False           # "Pick it" was pressed
        self.abort = self.halted = False
        self.working = False        # the picture is made while the arm moves
        self.last = None            # (center, color, bowl) of the last pick, not checked yet

    def say(self, text):
        self.robot.say(text)

    def dropped(self, block, bin_name):
        self.last = block["center"], block["color"], bin_name

    def table(self, places):
        """Look whether the last block is really gone, and only then count it."""
        if self.last:
            center, color, bin_name = self.last
            self.last = None
            if any(kin_sort.near(center, p) for p in places):
                self.say(f"missed the {color} block, trying again")
            else:
                self.robot.counts[bin_name] += 1

    def show(self, view, note):
        if self.eyes.hand:
            x, y, w, h = self.eyes.hand
            cv2.rectangle(view, (x, y), (x + w, y + h), (255, 0, 255), 2)
        if self.pick:
            self.pick, self.go = False, True
        if not self.working:
            self.robot.arm.label = ""
        self.robot.check_page()
        self.robot.show(view, note)

    def hold(self):
        """The arm asks this before and during every move: True = stop and wait."""
        self.working = True
        try:
            keep = super().hold()
        finally:
            self.working = False
        if not self.abort:
            return keep
        if self.halted:                         # the arm stands still now: leave the move
            raise Stopped("disconnected")
        self.halted = True
        return True


class Robot:
    """Owns the camera and the arm. One worker thread does all the work, the web page only
    leaves wishes (command) and reads the state (snapshot)."""

    def __init__(self, hardware, demo=None):
        self.hardware, self.demo = hardware, demo
        self.state = "off"          # off, connecting, ready, sorting, moving
        self.note = self.error = ""
        self.cap = self.arm = self.eyes = self.screen = None
        self.counts = dict.fromkeys(PLACES[1:], 0)
        self.lines, self.line_no = [], 0
        self.jobs = queue.Queue()
        self.wanted, self.lock = {}, threading.Lock()       # servo moves asked for by hand
        self.place = None           # a place asked for with a "Go to" button
        self.jpeg, self.picture_no = None, 0
        self.new = threading.Condition()
        self.pages, self.page_at, self.videos = 0, time.time(), 0
        self.newest = 0             # the panel tab opened last (a time): only that one stays connected
        self.seen = 0
        self.thread = threading.Thread(target=self._work, daemon=True)
        self.thread.start()

    # ------------------------------------------------------------ for the web page

    def say(self, text):
        text = text.strip()
        print(text)
        self.line_no += 1
        self.lines = self.lines[-59:] + [{"n": self.line_no, "at": time.strftime("%H:%M:%S"), "text": text}]

    def snapshot(self):
        screen, eyes, arm = self.screen, self.eyes, self.arm
        return {
            "state": self.state, "note": self.note, "error": self.error, "demo": bool(self.demo),
            "step": arm.label if arm else "", "angles": dict(arm.angles) if arm else {},
            "paused": bool(screen and screen.paused), "finishing": bool(screen and screen.quit),
            "ask": bool(screen and screen.manual), "hand": bool(eyes and eyes.hand),
            "counts": dict(self.counts), "log": self.lines,
        }

    def command(self, name, data):
        """Do what a button asks. Returns None, or the reason why not."""
        screen, state = self.screen, self.state
        if name == "connect":
            if state != "off":
                return "Already connected."
            self.jobs.put(("connect", None))
        elif self.demo and name in ("block", "hand", "clear"):
            getattr(self.demo, name)(**data)
        elif state in ("off", "connecting") or not screen:
            return "Connect first."
        elif name == "stop":
            screen.paused = True
        elif name == "go_on":
            screen.paused = False
        elif name == "disconnect":
            screen.abort = screen.quit = True
        elif name == "ask":
            screen.manual = bool(data["on"])
        elif name == "zero":
            self.counts = dict.fromkeys(self.counts, 0)
        elif name == "finish" and state == "sorting" and screen.paused and not self.arm.label:
            screen.quit = True                  # stopped between two blocks: nothing has to move
            screen.paused = False               # after quit, so that no new pick can begin
        elif screen.paused:
            return "The arm is stopped. Press Go on first."
        elif name in ("finish", "relearn", "pick"):
            if state != "sorting":
                return "The arm is not sorting."
            setattr(screen, "quit" if name == "finish" else name, True)
        elif name == "move" and state in ("ready", "moving"):
            ch, deg = int(data["channel"]), int(data["degrees"])
            if ch not in armlib.CHANNELS or not 0 <= deg <= 180:
                return "No such servo or angle."
            with self.lock:
                self.wanted[ch] = deg
        elif name == "place" and state in ("ready", "moving"):
            if data["to"] not in PLACES:
                return "No such place."
            with self.lock:                     # during a move: go there next. The last press counts
                self.place, self.wanted = data["to"], {}
        elif name in ("move", "place"):
            return "Sorting is on. Press Finish sorting first, then move the arm by hand."
        elif name == "start" and state == "ready":
            self.jobs.put(("sort", None))
        elif name == "start" and state == "sorting":
            pass                                # a double click: it is sorting already
        else:
            return "The arm is still moving. Press it again when the panel says Ready."
        return None

    def show(self, view, note):
        self.note = note
        if self.videos:
            ok, jpeg = cv2.imencode(".jpg", view, [cv2.IMWRITE_JPEG_QUALITY, 85])
            with self.new:
                self.jpeg, self.picture_no = jpeg.tobytes(), self.picture_no + 1
                self.new.notify_all()

    def check_page(self):
        """Nobody can press STOP when the page is closed, so then the arm must not work."""
        if self.pages:
            self.page_at = time.time()
        elif (self.state in ("sorting", "moving") and not self.screen.paused
              and time.time() - self.page_at > NOBODY_S):
            self.screen.paused = True
            self.say("the page was closed: the arm stopped")

    # ------------------------------------------------------------ the worker thread

    def _work(self):
        while True:
            try:
                if self.state == "off":
                    self._connect() if self.jobs.get()[0] == "connect" else None
                elif self.screen.abort:
                    self._close("")
                else:
                    self._next_job()
            except Stopped:
                self._close("")
            except Exception as e:
                self.say(f"error: {e}")
                self._close(str(e))

    def _connect(self):
        self.state, self.error, self.note = "connecting", "", "looking for the camera"
        self.cfg, self.poses = kin.load(), armlib.load_poses()
        self.vision = detect.load_settings()
        bad = kin.missing(self.cfg) + [f"pose '{n}'" for n in PLACES if n not in self.poses]
        if bad:
            raise RuntimeError("Still to be calibrated: " + ", ".join(bad) + ". Run kin_calibrate.py.")
        self.cap, arm = self.hardware(self.cfg, self.vision, self)
        angles = {int(c): a for c, a in self.poses["home"].items()}
        known = arm.positions()                 # the rest is a guess: the home angles
        angles.update(known)
        self.arm = WatchedArm(arm, angles)
        self.eyes = kin_sort.Eyes(self.cap)
        self.screen = Screen(self, self.eyes, self.cfg)
        arm.hold = self.screen.hold
        self.seen = 0
        self.say("connected")
        if not known:
            self.say("The servo board does not know where the arm is. That is normal after the power was off: "
                     "it goes home in quick jumps, so keep clear. Otherwise check the SDA and SCL wires.")
        if not arm.can_pause:
            self.say("old servo_control.ino on the Uno: STOP works only after the move under way. Upload it again.")
        self._go_home(known)

    def _go_home(self, known):
        """Right after connecting. known = the servos whose place the servo board knows."""
        home = {int(c): a for c, a in self.poses["home"].items() if int(c) != armlib.GRIPPER}
        if all(c in known and abs(known[c] - a) <= 1 for c, a in home.items()):
            return                              # it is there already
        screen = self.screen
        self.state, screen.working = "moving", True
        try:
            start = time.time() + COUNTDOWN_S
            while time.time() < start:
                self.arm.label = f"going home in {int(start - time.time()) + 1}"
                self._look()
                if screen.abort:
                    raise Stopped
                if screen.paused:               # after Go on: count again from the beginning
                    start = time.time() + COUNTDOWN_S
        finally:
            screen.working = False
        self.arm.label = "going to home"
        # an unknown servo jumps. One after the other: less force and less current. Shoulder first = up
        for c in sorted(home, key=[1, 2, 7, 4, 0].index):
            if c not in known:
                self.arm.move_many({c: home[c]})
                time.sleep(JUMP_S)
        sortlib.carry(self.arm, self.poses, "home")

    def _look(self):
        """Show the next picture, without looking for blocks."""
        self.seen, frame = self.eyes.next(self.seen)
        if frame is None:
            raise RuntimeError("The camera stopped. Check its USB cable.")
        view = detect.draw(frame, [], self.vision["roi"], False, 0, False)
        kin_sort.draw_area(view, self.cfg)
        self.screen.show(view, "")

    def _next_job(self):
        """Do one wish. Without any: show the next picture."""
        with self.lock:
            place, self.place = self.place, None
            wanted = {}
            if not place:
                wanted, self.wanted = self.wanted, {}
        if place:
            self.state, self.arm.label = "moving", f"going to {place}"
            sortlib.carry(self.arm, self.poses, place)
            return
        if wanted:
            self.state, self.arm.label = "moving", "moving by hand"
            self.arm.move_many(wanted)
            return
        self.state = "ready"
        try:
            job, _ = self.jobs.get_nowait()
        except queue.Empty:
            self._look()
            return
        if job == "sort":
            self._sort()
        self.jobs = queue.Queue()               # forget double clicks

    def _sort(self):
        screen = self.screen
        self.state, self.arm.label = "sorting", "going home"
        screen.quit = screen.relearn = screen.pick = False
        self.eyes.learn(None)
        self.say("sorting started")
        sortlib.carry(self.arm, self.poses, "home")
        failed = kin_sort.sort_blocks(self.arm, self.poses, self.cfg, self.eyes, screen, self.vision)
        if screen.abort:
            raise Stopped
        if failed:
            raise RuntimeError("Sorting stopped. " + self.lines[-1]["text"].removeprefix("stopped: "))
        screen.table([])                        # the last pick, if it was not checked yet
        screen.quit = False
        self.eyes.learn(None)                   # you may put your hands on the table now
        self.say("sorting finished")

    def _close(self, error):
        arm, eyes, cap = self.arm, self.eyes, self.cap
        self.error, self.note = error, ""
        self.arm = self.eyes = self.cap = self.screen = None
        self.wanted, self.place, self.jobs = {}, None, queue.Queue()
        if eyes:
            eyes.close()
        if arm:
            arm.arm.close()
        if cap:
            cap.release()
        self.state = "off"
        self.say("disconnected - the arm stays where it is" if arm else "not connected")

    def shut_down(self):
        if self.screen:
            self.command("disconnect", {})
            end = time.time() + 6
            while self.state != "off" and time.time() < end:
                time.sleep(0.05)


def real_hardware(index=None):
    """Returns the function that opens the real camera and the Uno."""
    def open_both(cfg, vision, robot):
        first = cfg["camera"].get("index", 0) if index is None else index
        cap, _ = detect.open_table_camera(first, vision["roi"])
        if cap is None:
            raise RuntimeError("No camera sees the white table. Check that the webcam is plugged in, the light "
                               "is on, and no other program uses the camera.")
        robot.cap, robot.note = cap, "waking up the Arduino"
        try:
            return cap, armlib.Arm()
        except Exception as e:
            raise RuntimeError(f"Cannot open the Arduino on {armlib.PORT}. Check the USB cable and close "
                               f"other scripts. ({e})")
    return open_both


class Page(BaseHTTPRequestHandler):
    """Answers the browser: the page, the video, the state, and the buttons."""
    robot = None

    def log_message(self, *args):
        pass

    def allowed(self):
        """Only this page may steer the arm, not some other website open in the browser."""
        port = self.server.server_address[1]
        if self.headers.get("Host") in (f"localhost:{port}", f"127.0.0.1:{port}"):
            return True
        self.send_error(403)
        return False

    def head(self, kind, length=None):
        self.send_response(200)
        self.send_header("Content-Type", kind)
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Frame-Options", "DENY")
        if length is not None:
            self.send_header("Content-Length", str(length))
        self.end_headers()

    def do_GET(self):
        if not self.allowed():
            return
        path, _, query = self.path.partition("?")
        if path != "/" and self.headers.get("Sec-Fetch-Site", "same-origin") not in ("same-origin", "none"):
            self.send_error(403)                # another website wants to look
            return
        try:
            if path == "/":
                body = PAGE.read_bytes()
                self.head("text/html; charset=utf-8", len(body))
                self.wfile.write(body)
            elif path == "/state":
                self.send_state(int(query[4:]) if query[4:].isdecimal() else 0)     # "tab=<time>"
            elif path == "/now":                # the state once, for a look from outside
                body = json.dumps(self.robot.snapshot()).encode()
                self.head("application/json", len(body))
                self.wfile.write(body)
            elif path == "/video":
                self.send_video()
            else:
                self.send_error(404)
        except OSError:
            pass                                # the page was closed

    def send_state(self, tab):
        """Keep sending the state: at once when it changes, and twice a second anyway.

        Only to the newest tab. A browser allows 6 connections to one address: with many tabs
        open they would all be taken, and no button would work any more, not even STOP."""
        robot, before, at = self.robot, None, 0
        with robot.lock:
            old = tab < max(robot.newest, 1)
            if not old:
                robot.newest = tab
                robot.pages += 1
        if old:
            self.send_response(204)             # tells the browser: do not try again
            self.end_headers()
            return
        try:
            self.head("text/event-stream")
            while robot.newest == tab:
                now = json.dumps(robot.snapshot())
                if now != before or time.time() - at > 0.5:
                    self.wfile.write(f"data: {now}\n\n".encode())
                    before, at = now, time.time()
                time.sleep(0.05)
        finally:
            with robot.lock:
                robot.pages -= 1

    def send_video(self):
        """One JPEG picture after the other: the browser shows them as a film."""
        self.head("multipart/x-mixed-replace; boundary=frame")
        robot, shown = self.robot, self.robot.picture_no
        with robot.lock:
            robot.videos += 1
        try:
            while robot.state != "off":
                with robot.new:
                    robot.new.wait_for(lambda: robot.picture_no != shown, timeout=1)
                    jpeg, number = robot.jpeg, robot.picture_no
                if number != shown:
                    shown = number
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpeg)
                                     + jpeg + b"\r\n")
        finally:
            with robot.lock:
                robot.videos -= 1

    def do_POST(self):
        size = self.headers.get("Content-Length", "")       # read it even when it is refused below:
        sent = self.rfile.read(min(int(size), 10000)) if size.isdecimal() else b""  # a clean answer
        # the X-Panel header: a browser does not let other websites send it
        if not self.allowed():
            return
        if self.path != "/do" or self.headers.get("X-Panel") != "1":
            self.send_error(403)
            return
        try:
            data = json.loads(sent)
            name = data.pop("name")
            problem = self.robot.command(name, data)
            if problem:
                print(f"button {name} {data or ''}: {problem}")
        except (ValueError, KeyError, TypeError, AttributeError) as e:
            problem = f"not understood: {e}"
        body = json.dumps({"problem": problem}).encode()
        self.head("application/json", len(body))
        self.wfile.write(body)


class Server(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = False                 # on Windows two programs could share the port


def main(argv):
    if "--demo" in argv:
        from gui_demo import World
        world = World()
        robot = Robot(world.open, world)
    else:
        robot = Robot(real_hardware(next((int(a) for a in argv if a.isdigit()), None)))
    Page.robot = robot
    url = f"http://localhost:{PORT}"
    try:
        server = Server(("127.0.0.1", PORT), Page)
    except OSError:
        print(f"The control panel is already running: {url}")
        return 1
    print(__doc__)
    print(f"open: {url}")
    if "--no-browser" not in argv:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("closing ...")
    finally:
        robot.shut_down()
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
