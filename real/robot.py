"""The API a real-robot program uses (Claude writes the programs; see real/tasks/).

    from real.robot import Robot
    with Robot(episode_dir, perception="sam3") as r:
        cap = r.find("orange capsule", colour="orange", max_cm=6)
        zone = r.find("square of masking tape on the table", tape=True)
        r.move(cap, r.inside(zone))

Motion never goes straight to the motors. move() posts a step to the live server (:8010); the planner already running
there (real/skill_runner.py in ~/workspace/robot-guide-3d) plans it, and a person approves it on the live page with the
e-stop at hand. The program waits for the step to finish, fail, be refused or be cancelled.

The episode folder gets: video.mp4 (torso camera, perception drawn over the first seconds, status line), perception/,
program.py, log.txt, result.json.
"""
from __future__ import annotations

import json, threading, time, urllib.error, urllib.request
from pathlib import Path

import cv2
import numpy as np

from . import perceive as P

LIVE = P.LIVE


def _post(path, body):
    req = urllib.request.Request(LIVE + path, json.dumps(body).encode(), {"Content-Type": "application/json"})
    try:
        return json.loads(urllib.request.urlopen(req, timeout=15).read()), None
    except urllib.error.HTTPError as e:
        return None, e.read().decode(errors="replace")


def _get(path):
    return json.loads(urllib.request.urlopen(LIVE + path, timeout=10).read())


class Recorder(threading.Thread):
    """Torso camera frames to an MP4 at `fps`, with a status line and the latest perception drawing in a corner."""

    def __init__(self, path: Path, fps=10, cam="zed"):
        super().__init__(daemon=True)
        self.path, self.fps, self.cam = path, fps, cam
        self.status, self.inset, self.stop_flag, self.n = "", None, threading.Event(), 0

    def run(self):
        out, have, period = None, "-1", 1.0 / self.fps
        nxt = time.time()
        while not self.stop_flag.is_set():
            try:
                r = urllib.request.urlopen(f"{LIVE}/image?cam={self.cam}&have={have}", timeout=5)
                if r.status == 204:
                    continue
                have = r.headers.get("X-Seq", have)
                img = cv2.imdecode(np.frombuffer(r.read(), np.uint8), cv2.IMREAD_COLOR)
            except Exception:
                time.sleep(0.2)
                continue
            if time.time() < nxt:
                continue
            nxt += period
            if out is None:
                h, w = img.shape[:2]
                out = cv2.VideoWriter(str(self.path.with_suffix(".tmp.mp4")), cv2.VideoWriter_fourcc(*"mp4v"), self.fps, (w, h))
            if self.inset is not None:
                h, w = img.shape[:2]
                iw = w // 3
                ins = cv2.resize(self.inset, (iw, iw * self.inset.shape[0] // self.inset.shape[1]))
                img[h - ins.shape[0] - 8:h - 8, w - iw - 8:w - 8] = ins
            cv2.rectangle(img, (0, 0), (img.shape[1], 34), (0, 0, 0), -1)
            cv2.putText(img, f"{time.strftime('%H:%M:%S')}  {self.status}"[:110], (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                        (255, 255, 255), 2)
            out.write(img)
            self.n += 1
        if out is not None:
            out.release()
            _h264(self.path.with_suffix(".tmp.mp4"), self.path)


def _h264(src: Path, dst: Path):
    """Browsers do not play mp4v; re-encode with ffmpeg when it exists, else keep mp4v."""
    import shutil, subprocess
    try:
        import imageio_ffmpeg
        exe = imageio_ffmpeg.get_ffmpeg_exe()
    except Exception:
        exe = shutil.which("ffmpeg")
    if exe:
        r = subprocess.run([exe, "-y", "-loglevel", "error", "-i", str(src), "-c:v", "libx264", "-pix_fmt", "yuv420p",
                            "-movflags", "+faststart", str(dst)], capture_output=True)
        if r.returncode == 0:
            src.unlink()
            return
    src.rename(dst)


class Robot:
    def __init__(self, episode_dir, perception="sam3", approve_timeout_s=600, record=True, dry=False, auto_approve=False):
        assert perception in ("sam3", "classic")
        self.dir = Path(episode_dir)
        (self.dir / "perception").mkdir(parents=True, exist_ok=True)
        self.perception, self.approve_timeout_s, self.dry = perception, approve_timeout_s, dry
        # auto_approve: nobody at the live page; approve a plan only if the planner marks it complete and ok (user's
        # instruction, 2026-12-14). The planner's collision checks and the executor's tracking checks still apply.
        self.auto_approve = auto_approve
        self.calls, self.steps, self.log_lines = [], [], []
        self.rec = Recorder(self.dir / "video.mp4") if record else None
        self.t0 = time.time()

    # ------------------------------------------------------------------ lifecycle
    def __enter__(self):
        if self.rec:
            self.rec.start()
        self.say(f"start, perception = {self.perception}")
        return self

    def __exit__(self, *exc):
        time.sleep(1.5)                                     # a moment of the final scene in the video
        if self.rec:
            self.rec.stop_flag.set()
            self.rec.join(timeout=60)
        (self.dir / "log.txt").write_text("\n".join(self.log_lines) + "\n")
        return False

    def say(self, text):
        line = f"[{time.time() - self.t0:6.1f}s] {text}"
        print(line, flush=True)
        self.log_lines.append(line)
        if self.rec:
            self.rec.status = text

    # ------------------------------------------------------------------ perception
    def look(self) -> P.Frame:
        return P.grab()

    def find(self, query, colour=None, tape=False, min_cm=1.0, max_cm=25.0, frame=None):
        """Find one thing. sam3: by the text `query`. classic: by `colour` (an object standing on the table) or
        `tape=True` (a closed line of tape on the table). Returns a Thing (pos, top, size, score) or None."""
        fr = frame or self.look()
        t = time.time()
        try:
            if self.perception == "sam3":
                th = P.find_sam3(fr, query, flat=tape)
            elif tape:
                th = P.find_tape_square(fr, query)
            else:
                if colour is None:
                    raise ValueError("classic perception needs a colour")
                th = P.find_blob(fr, colour, query, min_cm=min_cm, max_cm=max_cm)
            err = None
        except Exception as e:
            th, err = None, f"{type(e).__name__}: {e}"
        i = len(self.calls)
        vis = P.draw(fr.rgb, [th], f"#{i + 1} {self.perception}: \"{query}\" " + ("found" if th else "NOT FOUND"))
        cv2.imwrite(str(self.dir / "perception" / f"{i:02d}.jpg"), cv2.cvtColor(vis, cv2.COLOR_RGB2BGR))
        if self.rec:
            self.rec.inset = cv2.cvtColor(vis, cv2.COLOR_RGB2BGR)
        rec = {"i": i, "query": query, "method": self.perception, "found": th is not None, "error": err,
               "ms": round((time.time() - t) * 1000), "score": th.score if th else None,
               "pos": th.pos if th else None, "size": th.size if th else None, "top": th.top if th else None}
        self.calls.append(rec)
        self.say(f"find {query!r}: {th!r}" if th else f"find {query!r}: not found {err or ''}")
        return th

    @staticmethod
    def inside(zone, margin=0.03, reach_x=0.50):
        """A point inside a flat zone, kept within the arms' reach: the zone's centre, pulled towards the robot (x down)
        to at most reach_x, but always `margin` inside the zone's near edge."""
        x0 = zone.pos[0] - zone.size[0] / 2 + margin
        x = max(min(zone.pos[0], reach_x), x0)
        return [x, zone.pos[1], zone.pos[2]]

    @staticmethod
    def contains(zone, pos, margin=0.0):
        return (abs(pos[0] - zone.pos[0]) <= zone.size[0] / 2 - margin and
                abs(pos[1] - zone.pos[1]) <= zone.size[1] / 2 - margin)

    # ------------------------------------------------------------------ motion (through the planner + approval)
    def _match(self, thing, max_d=0.06):
        """The live object layer's object nearest to what the program found (the planner moves objects by id)."""
        objs = _get("/objects")["objects"]
        best = min(objs, key=lambda o: np.hypot(o["pos"][0] - thing.pos[0], o["pos"][1] - thing.pos[1]), default=None)
        if best is None:
            return None, None
        d = float(np.hypot(best["pos"][0] - thing.pos[0], best["pos"][1] - thing.pos[1]))
        # the size must fit too: a capsule lying on a box is merged into the box in the object layer, and the nearest
        # object by position alone was the box (2026-12-14: the arm moved the box, the capsule fell off)
        seen = max(thing.size[:2]) if thing.size else None
        r = best.get("r") or (max((best.get("box") or {}).get("size", [0, 0])[:2]) / 2 if best.get("box") else None)
        if seen and r and 2 * r > max(2.0 * seen, seen + 0.04):
            self.say(f"move: nearest tracked object {best['id']} is {200 * r:.0f} cm wide, the program's object "
                     f"{100 * seen:.0f} cm: not the same thing")
            return None, d
        return (best if d <= max_d else None), d

    def move(self, thing, to, text=None, on=None) -> bool:
        """Pick `thing` and put it down at `to` ([x, y, z]). True when the planner ran it to the end."""
        if thing is None:
            self.say("move: nothing to move (perception found nothing)")
            return False
        obj, d = self._match(thing)
        if obj is None:
            self.say(f"move: no tracked object within 6 cm of {thing.name!r} (nearest {d})")
            self.steps.append({"text": text, "status": "no_match", "d": d})
            return False
        text = text or f"[final-project] move {thing.name} to ({to[0]:.2f}, {to[1]:.2f})"
        on_id = "table"
        if on is not None:                                   # put it on/in another object: the planner wants its id
            tgt, _ = self._match(on, max_d=0.06)
            if tgt is None:
                self.say(f"move: cannot find {on.name!r} in the object layer"); self.steps.append({"text": text, "status": "no_match"})
                return False
            # put it in at the rim's height: the base of the object goes there (asking for the target's base height
            # pushed it through the mug's bottom: "the object would hit the surface")
            on_id, to = tgt["id"], [tgt["pos"][0], tgt["pos"][1], tgt["pos"][2] + (tgt.get("h") or 0.09)]
        body = {"kind": "move", "text": text[:200], "object": obj["id"], "to": [float(v) for v in to], "on": on_id}
        for k in ("r", "h", "box"):
            if obj.get(k) is not None:
                body[k] = obj[k]
        if self.dry:
            self.say(f"DRY RUN: would post step: move {obj['id']} to ({to[0]:.3f}, {to[1]:.3f})")
            self.steps.append({"text": text, "object": obj["id"], "to": to, "status": "dry_run"})
            return False
        st, err = _post("/step", body)
        if err:
            self.say(f"move: step rejected: {err}")
            self.steps.append({"text": text, "status": "rejected", "why": err})
            return False
        sid = st["id"]
        self.say(f"step {sid} queued ({obj['id']}, {d * 100:.1f} cm from the program's estimate): waiting for plan and approval")
        last, t0, approved = None, time.time(), False
        while True:
            s = _get(f"/step/{sid}")
            if s["status"] != last:
                last = s["status"]
                why = f": {s.get('why')}" if s.get("why") else ""
                self.say(f"step {sid} {last}{why}" + ("  -> approve it on the live page (:8010)" if last == "proposed" else ""))
                if last == "proposed" and self.auto_approve:
                    p = s.get("plan") or {}
                    if p.get("ok") and p.get("complete"):
                        _post(f"/step/{sid}/approve", {"version": p["version"]})
                        self.say(f"step {sid}: plan ok ({p.get('arm')} arm, {p.get('duration_s')} s, warnings "
                                 f"{p.get('warnings')}): approved by Claude (auto-approve)")
                    else:
                        _post(f"/step/{sid}/cancel", {})
                        self.say(f"step {sid}: plan not ok, cancelled")
            if last in ("approved", "running"):
                approved = True
            if last in ("finished", "done", "failed", "refused", "cancelled"):
                break
            if not approved and time.time() - t0 > self.approve_timeout_s:
                _post(f"/step/{sid}/cancel", {})
                self.say(f"step {sid}: no approval in {self.approve_timeout_s} s, cancelled")
                last = "timeout"
                break
            time.sleep(0.3)
        if last == "finished":                               # give the cameras a moment to see it at the destination
            for _ in range(20):
                time.sleep(0.5)
                if _get(f"/step/{sid}")["status"] == "done":
                    last = "done"
                    break
        self.steps.append({"id": sid, "text": text, "object": obj["id"], "to": to, "status": last,
                           "why": s.get("why"), "plan": s.get("plan")})
        return last in ("finished", "done")
