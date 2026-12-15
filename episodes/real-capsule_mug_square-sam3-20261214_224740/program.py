"""Put the orange capsule in the white mug, then put the mug inside the taped square.
(Written by Claude; the same program runs with either perception.)"""
TEXT = "Put the orange capsule in the white mug, then the mug inside the taped square"
CAPSULE = dict(query="orange coffee capsule", colour="orange", max_cm=6)
OBJECT = dict(query="white mug", colour="white", min_cm=5, max_cm=14)       # the object judged at the end
ZONE = dict(query="square of masking tape on the table", tape=True)


def run(r):
    cap, mug, zone = r.find(**CAPSULE), r.find(**OBJECT), r.find(**ZONE)
    if cap is None or mug is None or zone is None:
        r.say("cannot see the capsule, the mug or the square: stop")
        return
    # 1. capsule into the mug
    if not r.move(cap, mug.pos, text="Put the orange capsule in the white mug", on=mug):
        r.say("the capsule did not go into the mug: stop")
        return
    # 2. look again (the mug may have been nudged), then the mug into the square: spots just inside the near edge first
    mug = r.find(**OBJECT) or mug
    if r.contains(zone, mug.pos, margin=0.02):
        r.say("the mug is already inside the square")
        return
    x_near = zone.pos[0] - zone.size[0] / 2
    for dx in (0.025, 0.04, 0.05):
        for dy in (0.0, 0.04, -0.04):
            x, y = x_near + dx, zone.pos[1] + dy
            r.say(f"try to put the mug at ({x:.3f}, {y:.3f})")
            if r.move(mug, [x, y, zone.pos[2]], text="Put the white mug inside the taped square"):
                return
            if r.steps and r.steps[-1]["status"] != "refused":
                r.say(f"stop: step {r.steps[-1]['status']}")
                return


def check(P, fr, mug_pos):
    """Extra success condition: the capsule is in the mug (not seen on the table away from it)."""
    import math
    cap = P.find_sam3(fr, CAPSULE["query"])
    if cap is None:
        return True, "capsule not seen on the table (in the mug)"
    d = math.hypot(cap.pos[0] - mug_pos[0], cap.pos[1] - mug_pos[1])
    return d < 0.05, f"capsule seen {100 * d:.0f} cm from the mug's centre"
