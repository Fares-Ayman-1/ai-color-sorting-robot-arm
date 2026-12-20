"""Find objects on the table with the webcam and name their color.

Run:   python detect.py            (camera 1 = USB webcam, 0 = laptop camera)
       python detect.py 0

Close the Windows Camera app (or anything else using the webcam) first.

Keys (click the video window first)
  r    drag a box around the work area, then Enter (ignores the arm and the room)
  b    remember the EMPTY work area (then white/black objects are found too)
  c    forget that background (back to colored-objects-only)
  + -  ignore smaller / allow smaller objects
  q    quit

Colors reported: red, green, yellow, other.
Once the background is learned, shadows are ignored: a shadow only makes the white table
darker, an object also changes its color. (So a white or grey object is not seen.)
Position is the object's center in pixels from the top-left of the picture.
"""
import json
import sys
from pathlib import Path

import cv2
import numpy as np

SETTINGS = Path(__file__).with_name("vision.json")
COLOR_CHANGE = 0.25        # how much the color must change to count as an object (a shadow: < 0.1)
BLACK = 0.30               # darker than this share of the empty table = a black object, not a shadow
SHADOW_SHIFT = (-19, 9)    # pixels from a block's own center to the center of block + its shadow
MAX_BLOCK = 14000          # bigger than this (640x480 pixels) is not a block (blocks: 4000..8000)
SKIN = 80                  # color strength (HSV saturation) of skin is above this; a tan bowl's is below
HAND_PIXELS = 1800         # skin-colored pixels in the 320x240 picture that count as a hand
HUGE_PIXELS = 26000        # ... or anything new this big (a hand or sleeve right under the camera)
PAINT = 41                 # less color than this (HSV saturation, board = white) is bare table:
                           # the empty board stays below 36, recorded blocks are above 46
ONE_BLOCK = 8600           # a patch bigger than this with dents in its outline, or bigger than
TWO_BLOCKS = 10000         # this, or with two colors, is blocks touching
TABLE_WHITE = 0.35         # share of the work area that must be white (the real table: above 0.9)
COLOR_CAST = 1.2           # ... or the whole picture changing color (a hand covering most of it)
DRAW = {"red": (0, 0, 255), "green": (0, 200, 0), "yellow": (0, 220, 255), "other": (255, 120, 0)}


def load_settings():
    s = {"roi": None, "min_area": 800}
    if SETTINGS.exists():
        s.update(json.loads(SETTINGS.read_text(encoding="utf-8")))
    return s


def save_settings(s):
    SETTINGS.write_text(json.dumps(s, indent=2), encoding="utf-8")


def color_name(hsv_pixels):
    """Name the color of an object from its HSV pixels (OpenCV hue is 0..179)."""
    h, s, v = hsv_pixels[:, 0], hsv_pixels[:, 1], hsv_pixels[:, 2]
    colored = (s > 80) & (v > 50)
    if colored.mean() < 0.4:                      # white, black or grey object
        return "other"
    h = h[colored]
    shares = {
        "red": np.mean((h < 9) | (h >= 168)),
        "yellow": np.mean((h >= 18) & (h < 36)),
        "green": np.mean((h >= 36) & (h < 90)),
    }
    name = max(shares, key=shares.get)
    return name if shares[name] > 0.5 else "other"


def compare(picture, empty):
    """Compare a picture with the same view of the empty table (both blurred, BGR).

    Returns (light, change, gain):
      light   brightness of each pixel as a share of the empty table (shadow 0.4..0.9)
      change  how much its color changed, 0 = not at all (shadow < 0.1, block or hand > 0.3)
      gain    the camera's own brightness / white-balance drift, already taken out of both
    """
    ratio = (picture.astype(np.float32) + 1) / (empty.astype(np.float32) + 1)
    gain = np.median(ratio[::4, ::4].reshape(-1, 3), axis=0)
    ratio /= gain
    light = ratio.mean(axis=2)
    change = (ratio.max(axis=2) - ratio.min(axis=2)) / light
    return light, change, gain


def on_white(picture):
    """The picture as if the board were pure white: takes the camera's tint out."""
    board = np.median(picture[::4, ::4].reshape(-1, 3), axis=0) + 1
    table = (np.arange(256)[:, None] + 1) / board * 200
    return cv2.LUT(picture, np.clip(table, 0, 255).astype(np.uint8)[:, None, :])


def blobs(mask):
    """Clean up a mask and return the outlines in it."""
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask.astype(np.uint8) * 255, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)
    return cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]


def middle(contour):
    m = cv2.moments(contour)
    return m["m10"] / m["m00"], m["m01"] / m["m00"]


def grab_center(contour, with_shadow):
    """The point the arm is calibrated on: the center of the block TOGETHER WITH the small
    shadow right next to it (kin_calibrate.py saved its camera points that way).

    Measured when possible. If the result is not close to the usual shift, the shadow is
    missing or runs into something else (your shadow, another block): then use the usual shift."""
    x, y = middle(contour)
    usual = x + SHADOW_SHIFT[0], y + SHADOW_SHIFT[1]
    for c in with_shadow:
        if cv2.pointPolygonTest(c, (x, y), False) >= 0:
            u, v = middle(c)
            if max(abs(u - usual[0]), abs(v - usual[1])) <= 10:
                return u, v
    return usual


def is_several(hsv_pixels, contour):
    """Is this patch more than one block, touching each other? Too big, dents, or two colors."""
    area = cv2.contourArea(contour)
    dents = area < 0.94 * cv2.contourArea(cv2.convexHull(contour))     # one big brick has none
    if area > TWO_BLOCKS or (area > ONE_BLOCK and dents):
        return True
    h = hsv_pixels[(hsv_pixels[:, 1] > 80) & (hsv_pixels[:, 2] > 50), 0]
    if len(h) < 0.4 * len(hsv_pixels):
        return False
    shares = sorted([np.mean((h < 16) | (h >= 168)), np.mean((h >= 18) & (h < 36)),
                     np.mean((h >= 36) & (h < 90)), np.mean((h >= 90) & (h < 168))])
    return bool(shares[-2] > 0.25)


def detect(frame, roi=None, background=None, min_area=800):
    """Return a list of {color, center(x,y), box(x,y,w,h), area, edge, ...}, largest first.
    center  = the point to grab (see grab_center), middle = the middle of the block itself
    edge    = it touches the border of the work area (a bowl's contents, or a hand coming in)
    several = it looks like blocks touching each other
    outline = its corner points, to see how much room there is around it"""
    x0, y0, w0, h0 = roi if roi else (0, 0, frame.shape[1], frame.shape[0])
    crop = cv2.GaussianBlur(frame[y0:y0 + h0, x0:x0 + w0], (5, 5), 0)
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    true = cv2.cvtColor(on_white(crop), cv2.COLOR_BGR2HSV)
    with_shadow = None
    if background is None:
        mask = cv2.inRange(hsv, (0, 90, 60), (179, 255, 255)) > 0    # anything colorful
    else:
        back = cv2.GaussianBlur(background[y0:y0 + h0, x0:x0 + w0], (5, 5), 0)
        light, change, gain = compare(crop, back)
        # anything new but shadows. It must have a color of its own: if the learned table is
        # wrong somewhere, the white board there looks new too, and is not a block
        mask = ((change > COLOR_CHANGE) & (true[..., 1] > PAINT)) | (light < BLACK)
        with_shadow = blobs(np.abs(crop / gain - back).max(axis=2) > 40)

    objects = []
    found = [c for c in blobs(mask) if cv2.contourArea(c) >= min_area]
    for c in found:
        area = cv2.contourArea(c)
        inside = np.zeros(mask.shape, np.uint8)
        cv2.drawContours(inside, [c], -1, 255, -1)
        mx, my = cx, cy = middle(c)
        if with_shadow is not None:
            cx, cy = grab_center(c, with_shadow)
        x, y, w, h = cv2.boundingRect(c)
        objects.append({
            "color": color_name(hsv[inside > 0]),
            "center": (x0 + int(cx), y0 + int(cy)),
            "box": (x0 + x, y0 + y, w, h),
            "area": int(area),
            "middle": (x0 + int(mx), y0 + int(my)),
            "several": is_several(true[inside > 0], c),
            "outline": cv2.convexHull(c)[:, 0, :] + np.array([x0, y0]),
            "edge": x <= 2 or y <= 2 or x + w >= w0 - 2 or y + h >= h0 - 2,
        })
    return sorted(objects, key=lambda o: -o["area"])


def learn_empty(frame, roi, inside, min_area=800):
    """Make a picture of the EMPTY table from a frame that may already have blocks on it:
    the blocks are painted over with the table around them. (What touches the border of the
    work area and is not inside((x, y)) is a bowl, and stays.)
    Returns (picture, None) or (None, reason) when something too big is in the way."""
    plain = np.empty_like(frame)
    plain[:] = np.median(frame.reshape(-1, 3), axis=0)     # the table's color everywhere
    x, y, w, h = roi if roi else (0, 0, frame.shape[1], frame.shape[0])
    area = plain.copy()                                    # only the work area: bowls can be tan
    area[y:y + h, x:x + w] = frame[y:y + h, x:x + w]
    if find_hand(area, plain, 0.2, 45):                    # stricter: no bowls in here
        return None, "hand in view"
    empty = frame.copy()
    for o in detect(frame, roi, None, min_area):
        if o["area"] > MAX_BLOCK and o["edge"]:
            return None, "something big in view"
        if o["edge"] and not inside(o["center"]):
            continue                                   # a bowl: part of the empty table
        x, y, w, h = o["box"]
        # the block itself, plus the darker pixels that touch it (its shadow)
        x1, y1, x2, y2 = max(0, x - 70), max(0, y - 70), x + w + 70, y + h + 70
        grey = cv2.GaussianBlur(cv2.cvtColor(frame[y1:y2, x1:x2], cv2.COLOR_BGR2GRAY), (5, 5), 0)
        dark = (grey < 0.88 * np.median(grey)).astype(np.uint8)
        block = np.zeros_like(dark)
        block[max(0, y - y1 - 6):y - y1 + h + 6, max(0, x - x1 - 6):x - x1 + w + 6] = 1
        _, parts = cv2.connectedComponents(dark | block)
        hole = np.zeros(frame.shape[:2], np.uint8)
        hole[y1:y2, x1:x2] = parts == parts[y - y1 + h // 2, x - x1 + w // 2]
        hole = cv2.dilate(hole, np.ones((11, 11), np.uint8))
        empty = cv2.inpaint(empty, hole, 5, cv2.INPAINT_TELEA)
    return empty, None


def find_hand(frame, background, change_limit=0.28, skin=SKIN):
    """Box (x, y, w, h) of a hand or bare arm anywhere in the picture, or None.

    Looks for a big skin-colored patch that is not on the empty table. The robot itself is
    strong orange and black, so it does not count and this also works while it moves."""
    small = cv2.GaussianBlur(cv2.resize(frame, (320, 240)), (5, 5), 0)
    empty = cv2.GaussianBlur(cv2.resize(background, (320, 240)), (5, 5), 0)
    light, change, gain = compare(small, empty)
    if gain.max() > COLOR_CAST * gain.min():
        return 0, 0, frame.shape[1], frame.shape[0]
    new = (change > change_limit) | (light < BLACK)
    hsv = cv2.cvtColor(np.clip(small / gain, 0, 255).astype(np.uint8), cv2.COLOR_BGR2HSV)
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    skin = new & ((h < 22) | (h > 172)) & (s > skin) & (s < 150) & (v > 50)
    for mask, limit in ((skin, HAND_PIXELS), (new, HUGE_PIXELS)):
        mask = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        n, _, stats, _ = cv2.connectedComponentsWithStats(mask)
        if n > 1:
            x, y, w, h_, area = stats[1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])]
            if area > limit:
                kx, ky = frame.shape[1] / 320, frame.shape[0] / 240
                return int(x * kx), int(y * ky), int(w * kx), int(h_ * ky)
    return None


def draw(frame, objects, roi, learned, min_area, footer=True):
    view = frame.copy()
    if roi:
        x, y, w, h = roi
        cv2.rectangle(view, (x, y), (x + w, y + h), (255, 255, 255), 1)
    for o in objects:
        x, y, w, h = o["box"]
        cx, cy = o["center"]
        col = DRAW[o["color"]]
        cv2.rectangle(view, (x, y), (x + w, y + h), col, 2)
        cv2.circle(view, (cx, cy), 4, col, -1)
        cv2.putText(view, f"{o['color']} ({cx},{cy})", (x, max(15, y - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
    if not footer:
        return view
    mode = "background learned" if learned else "colored objects only"
    cv2.putText(view, f"objects: {len(objects)}  {mode}  min area {min_area}   r b c +/- q",
                (8, view.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    return view


def open_camera(index):
    for backend in (cv2.CAP_DSHOW, cv2.CAP_MSMF):
        cap = cv2.VideoCapture(index, backend)
        if cap.isOpened():
            for _ in range(10):
                ok, _frame = cap.read()
                if ok:
                    return cap
        cap.release()
    return None


def table_share(frame, roi=None):
    """How much of the work area is bright and colorless, 0..1: is this the white table?"""
    frame = cv2.resize(frame, (640, 480))
    x, y, w, h = roi if roi else (0, 0, 640, 480)
    hsv = cv2.cvtColor(frame[y:y + h, x:x + w], cv2.COLOR_BGR2HSV)
    return float(np.mean((hsv[..., 2] > 150) & (hsv[..., 1] < 70)))


def open_table_camera(first, roi=None, others=range(4)):
    """Open the camera that looks at the white table. Windows can swap the camera numbers
    after replugging, so if camera `first` shows something else the others are tried.
    Returns (camera, number) or (None, None)."""
    for index in [first] + [i for i in others if i != first]:
        cap = open_camera(index)
        if cap is None:
            print(f"camera {index}: no picture")
            continue
        frame = None
        for _ in range(25):                      # let it set its brightness
            ok, f = cap.read()
            frame = f if ok else frame
        share = table_share(frame, roi) if frame is not None else 0
        if share >= TABLE_WHITE:
            print(f"camera {index}: this is the table")
            return cap, index
        print(f"camera {index}: not the table (only {share:.0%} white)")
        cap.release()
    return None, None


def main(argv):
    index = int(argv[0]) if argv else 1
    cap = open_camera(index)
    if cap is None:
        print(f"Cannot get a picture from camera {index}.\n"
              "Close the Windows Camera app / WhatsApp / other video apps, or unplug and replug the webcam.\n"
              "The laptop camera is:  python detect.py 0")
        return 1
    s = load_settings()
    background = None
    last, steady = None, 0
    window = "detect"
    print(__doc__)
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print("camera stopped")
                return 1
            objects = detect(frame, s["roi"], background, s["min_area"])
            cv2.imshow(window, draw(frame, objects, s["roi"], background is not None, s["min_area"]))

            # print only when the scene changes and then stays the same for a few frames
            seen = sorted((o["color"], o["center"][0] // 25, o["center"][1] // 25) for o in objects)
            steady = steady + 1 if seen == last else 0
            last = seen
            if steady == 8:
                print("  |  ".join(f"{o['color']} at {o['center']}" for o in objects) or "no objects")

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                return 0
            if key == ord("r"):
                box = cv2.selectROI(window, frame, showCrosshair=False)
                s["roi"] = [int(v) for v in box] if box[2] > 10 and box[3] > 10 else None
                save_settings(s)
            elif key == ord("b"):
                background = frame.copy()
                print("background learned (the work area should be empty)")
            elif key == ord("c"):
                background = None
            elif key in (ord("+"), ord("=")):
                s["min_area"] += 200
                save_settings(s)
            elif key == ord("-"):
                s["min_area"] = max(200, s["min_area"] - 200)
                save_settings(s)
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
