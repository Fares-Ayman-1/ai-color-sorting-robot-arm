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
Position is the object's center in pixels from the top-left of the picture.
"""
import json
import sys
from pathlib import Path

import cv2
import numpy as np

SETTINGS = Path(__file__).with_name("vision.json")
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


def detect(frame, roi=None, background=None, min_area=800):
    """Return a list of {color, center(x,y), box(x,y,w,h), area}, largest first."""
    x0, y0, w0, h0 = roi if roi else (0, 0, frame.shape[1], frame.shape[0])
    crop = cv2.GaussianBlur(frame[y0:y0 + h0, x0:x0 + w0], (5, 5), 0)
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    if background is None:
        mask = cv2.inRange(hsv, (0, 90, 60), (179, 255, 255))        # anything colorful
    else:
        back = cv2.GaussianBlur(background[y0:y0 + h0, x0:x0 + w0], (5, 5), 0)
        diff = cv2.absdiff(crop, back).max(axis=2)
        mask = np.where(diff > 40, 255, 0).astype(np.uint8)           # anything new
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)

    objects = []
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for c in contours:
        area = cv2.contourArea(c)
        if area < min_area:
            continue
        inside = np.zeros(mask.shape, np.uint8)
        cv2.drawContours(inside, [c], -1, 255, -1)
        m = cv2.moments(c)
        x, y, w, h = cv2.boundingRect(c)
        objects.append({
            "color": color_name(hsv[inside > 0]),
            "center": (x0 + int(m["m10"] / m["m00"]), y0 + int(m["m01"] / m["m00"])),
            "box": (x0 + x, y0 + y, w, h),
            "area": int(area),
        })
    return sorted(objects, key=lambda o: -o["area"])


def draw(frame, objects, roi, learned, min_area):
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
