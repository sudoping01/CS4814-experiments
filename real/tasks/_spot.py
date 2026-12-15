"""Shared by the swap tasks: move one object to a spot remembered in real/spots.json (measured by SAM 3 as the
reference, before the tasks, so both perception conditions are judged against the same point)."""
import json, math
from pathlib import Path
SPOTS = Path(__file__).resolve().parent.parent / "spots.json"


def spot(name):
    return json.loads(SPOTS.read_text())[name]


def make(obj, spot_name, text):
    def run(r):
        thing = r.find(**obj)
        if thing is None:
            r.say(f"cannot see the {obj['query']}: stop")
            return
        x, y, z = spot(spot_name)
        r.say(f"target: {spot_name} ({x:.3f}, {y:.3f})")
        r.move(thing, [x, y, z], text=text)

    def judge(P, fr):
        th = P.find_sam3(fr, obj["query"])
        if th is None:
            return False, f"{obj['query']} not found after the run"
        x, y, _ = spot(spot_name)
        d = math.hypot(th.pos[0] - x, th.pos[1] - y)
        return d < 0.05, f"{obj['query']} {100 * d:.1f} cm from {spot_name}"
    return run, judge
