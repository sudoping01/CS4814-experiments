"""Real-robot perception for the final project: the torso camera (ZED, through the live server :8010), read-only.

Two ways to find a thing in the image, the study's two conditions:
- sam3     SAM 3 text-prompted segmentation (ASPIRE's service on :8114): find("orange capsule")
- classic  no segmentation model: colour thresholds (HSV) + height above the table (depth) + connected components,
           or, for tape on the table, bright low-saturation lines closed into a region. Parameters come from the
           program (colour, size), not from a learned model.

Either way a 2D mask becomes a 3D object with the depth image and the camera's calibration (K, T_world_cam).
"""
from __future__ import annotations

import base64, io, json, time, urllib.request, zlib
from dataclasses import dataclass, field

import cv2
import numpy as np

LIVE = "http://127.0.0.1:8010"
SAM3 = "http://127.0.0.1:8114"

# HSV ranges (OpenCV: H 0-179). Chosen on the lab's table (light wood): wood is H 10-25, S 60-140, V 150-255.
COLOURS = {
    "orange": [((0, 150, 90), (14, 255, 255)), ((170, 150, 90), (179, 255, 255))],
    "red": [((0, 160, 60), (8, 255, 255)), ((170, 160, 60), (179, 255, 255))],
    "white": [((0, 0, 185), (179, 45, 255))],
    "black": [((0, 0, 0), (179, 255, 70))],
    "blue": [((95, 80, 40), (130, 255, 255))],
    "green": [((40, 70, 40), (85, 255, 255))],
    "yellow": [((22, 120, 120), (35, 255, 255))],
}


def _get(url, timeout=10):
    return urllib.request.urlopen(url, timeout=timeout).read()


@dataclass
class Frame:
    rgb: np.ndarray            # H x W x 3, uint8
    depth: np.ndarray          # metres, 0 = no depth
    K: np.ndarray              # fx, fy, cx, cy
    T: np.ndarray              # world <- camera (OpenCV axes)
    plane_n: np.ndarray
    plane_c: np.ndarray
    t: float = field(default_factory=time.time)

    def world(self):
        """World xyz for every pixel (NaN where there is no depth) and height above the table."""
        if not hasattr(self, "_xyz"):
            h, w = self.depth.shape
            fx, fy, cx, cy = self.K
            u, v = np.meshgrid(np.arange(w), np.arange(h))
            z = self.depth.astype(np.float64)
            z[z <= 0] = np.nan
            cam = np.stack([(u - cx) / fx * z, (v - cy) / fy * z, z], -1)
            self._xyz = cam @ self.T[:3, :3].T + self.T[:3, 3]
            self._h = (self._xyz - self.plane_c) @ self.plane_n
        return self._xyz, self._h


def grab(cam="zed") -> Frame:
    """The newest colour image, depth and calibration. Colour and depth come from two requests ~tens of ms apart; the
    scene is still while we look, so that is fine."""
    d = np.load(io.BytesIO(_get(f"{LIVE}/raw_frame?cam={cam}")))
    jpg = _get(f"{LIVE}/frame.jpg?cam={cam}")
    rgb = cv2.cvtColor(cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB)
    tab = json.loads(_get(f"{LIVE}/objects"))["table"]["plane"]
    return Frame(rgb, d["depth"].astype(np.float32) / 10000.0, d["K"], d["T"], np.array(tab["n"]), np.array(tab["c"]))


@dataclass
class Thing:
    """What the program gets back from find()."""
    name: str
    method: str
    mask: np.ndarray
    score: float
    pos: list                  # base centre on the table, world metres [x, y, z]
    top: float                 # height of its top above the table, metres
    size: list                 # extent along x, y (world), metres
    box_px: list               # u0, v0, u1, v1
    ms: float

    def __repr__(self):
        p = ", ".join(f"{v:.3f}" for v in self.pos)
        return (f"<{self.name!r} via {self.method}: pos ({p}) top {self.top * 100:.1f} cm, "
                f"size {self.size[0] * 100:.1f} x {self.size[1] * 100:.1f} cm, score {self.score:.2f}>")


def to_thing(fr: Frame, mask, name, method, score, ms, flat=False) -> Thing | None:
    xyz, h = fr.world()
    m = mask & np.isfinite(h)
    if not flat:
        m &= h > 0.004                       # the object's own pixels, not the table around its edge
    if m.sum() < 20:
        return None
    p, hh = xyz[m], h[m]
    lo, hi = np.percentile(p[:, :2], 5, 0), np.percentile(p[:, :2], 95, 0)
    c = (lo + hi) / 2
    base = fr.plane_c[2] - ((c - fr.plane_c[:2]) @ fr.plane_n[:2]) / fr.plane_n[2]   # table z under the centre
    ys, xs = np.nonzero(mask)
    return Thing(name, method, mask, float(score), [float(c[0]), float(c[1]), float(base)],
                 0.0 if flat else float(np.percentile(hh, 95)), [float(v) for v in hi - lo],
                 [int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())], round(ms, 1))


# ---------------- SAM 3 ----------------
def sam3_masks(rgb, query, url=SAM3, timeout=60):
    ok, png = cv2.imencode(".png", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
    body = json.dumps({"image_base64": base64.b64encode(png.tobytes()).decode(), "text_prompt": query}).encode()
    req = urllib.request.Request(url + "/segment", body, {"Content-Type": "application/json"})
    out = json.loads(urllib.request.urlopen(req, timeout=timeout).read())
    res = []
    for it in out.get("results", []):
        h, w = it["shape"]
        raw = base64.b64decode(it["mask_base64"])
        try:
            arr = np.frombuffer(raw, np.uint8)
            if arr.size != h * w:
                arr = np.frombuffer(zlib.decompress(raw), np.uint8)
        except zlib.error:
            arr = np.frombuffer(raw, np.uint8)
        res.append((arr.reshape(h, w).astype(bool), float(it.get("score", 0))))
    return sorted(res, key=lambda r: -r[1])


SAM3_MIN_SCORE = 0.01


def find_sam3(fr: Frame, query, flat=False) -> Thing | None:
    t = time.time()
    masks = sam3_masks(fr.rgb, query)
    ms = (time.time() - t) * 1000
    for m, s in masks:
        if s < SAM3_MIN_SCORE:   # near-zero masks are noise (absent object); a real capsule scored 0.02
            continue
        th = to_thing(fr, m, query, "sam3", s, ms, flat)
        if th is not None:
            return th
    return None


# ---------------- classic image processing (no segmentation model) ----------------
def colour_mask(rgb, colour):
    hsv = cv2.cvtColor(cv2.GaussianBlur(rgb, (5, 5), 0), cv2.COLOR_RGB2HSV)
    m = np.zeros(rgb.shape[:2], np.uint8)
    for lo, hi in COLOURS[colour]:
        m |= cv2.inRange(hsv, np.array(lo), np.array(hi))
    return m > 0


def _workspace(fr, xy=((0.15, -0.6), (0.8, 0.6))):
    xyz, _ = fr.world()
    (x0, y0), (x1, y1) = xy
    with np.errstate(invalid="ignore"):
        return (xyz[..., 0] > x0) & (xyz[..., 0] < x1) & (xyz[..., 1] > y0) & (xyz[..., 1] < y1)


def find_blob(fr: Frame, colour, name=None, min_cm=1.0, max_cm=25.0, min_h=0.008, max_h=0.35) -> Thing | None:
    """A coloured object standing on the table: colour pixels that are also raised above the table, cleaned with
    opening/closing, split into connected components; the largest one whose size fits wins."""
    t = time.time()
    _, h = fr.world()
    with np.errstate(invalid="ignore"):
        raised = (h > min_h) & (h < max_h)
    m = colour_mask(fr.rgb, colour) & raised & _workspace(fr)
    m = cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    n, lab, stats, _ = cv2.connectedComponentsWithStats(m)
    best = None
    for i in np.argsort(-stats[1:, cv2.CC_STAT_AREA]) + 1:
        if stats[i, cv2.CC_STAT_AREA] < 40:
            break
        th = to_thing(fr, lab == i, name or f"{colour} object", "classic", 1.0, 0)
        if th and min_cm / 100 <= max(th.size) <= max_cm / 100:
            best = th
            break
    if best:
        best.ms = round((time.time() - t) * 1000, 1)
        best.score = float(min(1.0, best.mask.sum() / 400))      # bigger blob = more confident, a crude score
    return best


def find_tape_square(fr: Frame, name="taped square") -> Thing | None:
    """A square of masking tape on the table: bright, low-saturation, flat pixels (the tape), closed into lines; the
    largest roughly square contour; its inside is the region."""
    t = time.time()
    _, h = fr.world()
    hsv = cv2.cvtColor(cv2.GaussianBlur(fr.rgb, (5, 5), 0), cv2.COLOR_RGB2HSV)
    with np.errstate(invalid="ignore"):
        flat = np.abs(h) < 0.006
    tape = ((hsv[..., 1] < 13) & (hsv[..., 2] > 130) & flat & _workspace(fr)).astype(np.uint8) * 255
    # tape is a thin line: drop bright areas thicker than ~2 cm (sun glare, paper, a white box) with a top-hat
    tape = cv2.subtract(tape, cv2.morphologyEx(tape, cv2.MORPH_OPEN, np.ones((31, 31), np.uint8)))
    tape = cv2.morphologyEx(tape, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    cnts, hier = cv2.findContours(tape, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    best, best_a = None, 0
    for c, hi in zip(cnts, hier[0] if hier is not None else []):
        if hi[3] < 0:                         # only holes: the region a closed line of tape goes round
            continue
        a = cv2.contourArea(c)
        x, y, w, hh = cv2.boundingRect(c)
        if a < 3000 or not 0.5 < w / max(hh, 1) < 2.0 or a < 0.6 * w * hh:
            continue
        approx = cv2.approxPolyDP(c, 0.04 * cv2.arcLength(c, True), True)
        if 4 <= len(approx) <= 8 and a > best_a:
            best, best_a = approx, a
    if best is None:
        return None
    m = np.zeros(tape.shape, np.uint8)
    cv2.drawContours(m, [best], -1, 1, -1)
    m = cv2.erode(m, np.ones((5, 5), np.uint8)) > 0            # the inside, off the tape itself
    th = to_thing(fr, m, name, "classic", 1.0, (time.time() - t) * 1000, flat=True)
    return th


# ---------------- drawing ----------------
def draw(rgb, things, title=""):
    vis = rgb.copy()
    pal = [(255, 80, 80), (80, 200, 255), (120, 255, 120), (255, 200, 60)]
    for i, th in enumerate(t for t in things if t is not None):
        col = pal[i % len(pal)]
        over = vis.copy()
        over[th.mask] = col
        vis = cv2.addWeighted(over, 0.45, vis, 0.55, 0)
        cnts, _ = cv2.findContours(th.mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(vis, cnts, -1, col, 2)
        u0, v0, u1, v1 = th.box_px
        label = f"{th.name} {th.score:.2f}"
        cv2.putText(vis, label, (u0, max(18, v0 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
        cv2.putText(vis, label, (u0, max(18, v0 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
    if title:
        cv2.rectangle(vis, (0, 0), (vis.shape[1], 30), (0, 0, 0), -1)
        cv2.putText(vis, title, (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)
    return vis
